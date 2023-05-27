// SPDX-License-Identifier: GPL-2.0
/*
 * Anonymous Shared Memory Subsystem, ashmem
 *
 * Copyright (C) 2008 Google, Inc.
 * Robert Love <rlove@google.com>
 * Copyright (C) 2021 Sultan Alsawaf <sultan@kerneltoast.com>
 */

#define pr_fmt(fmt) "ashmem: " fmt

#include <linux/bitops.h>
#include <linux/capability.h>
#include <linux/export.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/mutex.h>
#include <linux/personality.h>
#include <linux/sched/mm.h>
#include <linux/seq_file.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include "ashmem.h"

/**
 * struct ashmem_area - The anonymous shared memory area
 * @lock:		Per-area lock protecting metadata and lazy shmem setup
 * @name:		The optional name in /proc/pid/maps
 * @file:		The shmem-based backing file
 * @size:		The size of the mapping, in bytes
 * @prot_mask:		The allowed protection bits, as PROT_* flags
 *
 * The lifecycle of this structure is from our parent file's open() until
 * its release().
 *
 * Warning: Mappings do NOT pin this structure; It dies on close()
 */
struct ashmem_area {
	struct mutex lock;
	char name[ASHMEM_FULL_NAME_LEN];
	struct file *file;
	size_t size;
	unsigned long prot_mask;
};

static struct kmem_cache *ashmem_area_cachep __read_mostly;

/*
 * A separate lockdep class for the backing shmem inodes to resolve the lockdep
 * warning about the race between kswapd taking fs_reclaim before inode_lock
 * and write syscall taking inode_lock and then fs_reclaim.
 * Note that such race is impossible because ashmem does not support write
 * syscalls operating on the backing shmem.
 */
static struct lock_class_key backing_shmem_inode_class;

#define PROT_MASK		(PROT_EXEC | PROT_READ | PROT_WRITE)

static int ashmem_open(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma;
	int ret;

	ret = generic_file_open(inode, file);
	if (unlikely(ret))
		return ret;

	asma = kmem_cache_zalloc(ashmem_area_cachep, GFP_KERNEL);
	if (unlikely(!asma))
		return -ENOMEM;

	mutex_init(&asma->lock);
	memcpy(asma->name, ASHMEM_NAME_PREFIX, ASHMEM_NAME_PREFIX_LEN);
	asma->prot_mask = PROT_MASK;
	file->private_data = asma;

	return 0;
}

static int ashmem_release(struct inode *ignored, struct file *file)
{
	struct ashmem_area *asma = file->private_data;

	if (asma->file)
		fput(asma->file);
	mutex_destroy(&asma->lock);
	kmem_cache_free(ashmem_area_cachep, asma);

	return 0;
}

static ssize_t ashmem_read_iter(struct kiocb *iocb, struct iov_iter *iter)
{
	struct ashmem_area *asma = iocb->ki_filp->private_data;
	struct file *vmfile;
	ssize_t ret;

	/* If size is not set, or set to 0, always return EOF. */
	if (!READ_ONCE(asma->size))
		return 0;

	vmfile = smp_load_acquire(&asma->file);
	if (!vmfile)
		return -EBADF;

	/*
	 * asma and vmfile are used outside the lock here. Once asma->file
	 * is published via smp_store_release(), it is never changed and will
	 * not be destroyed until all references to the ashmem file are
	 * dropped and ashmem_release() is called.
	 */
	ret = vfs_iter_read(vmfile, iter, &iocb->ki_pos, 0);
	return ret;
}

static loff_t ashmem_llseek(struct file *file, loff_t offset, int origin)
{
	struct ashmem_area *asma = file->private_data;
	struct file *vmfile;
	loff_t ret;

	if (!READ_ONCE(asma->size))
		return -EINVAL;

	vmfile = smp_load_acquire(&asma->file);
	if (!vmfile)
		return -EBADF;

	if (origin == SEEK_CUR) {
		if (check_add_overflow(file->f_pos, offset, &offset))
			return -EOVERFLOW;
		origin = SEEK_SET;
	}

	ret = vfs_llseek(vmfile, offset, origin);
	if (ret < 0)
		return ret;

	file->f_pos = ret;
	return ret;
}

static inline vm_flags_t calc_vm_may_flags(unsigned long prot)
{
	return _calc_vm_trans(prot, PROT_READ,  VM_MAYREAD) |
	       _calc_vm_trans(prot, PROT_WRITE, VM_MAYWRITE) |
	       _calc_vm_trans(prot, PROT_EXEC,  VM_MAYEXEC);
}

static int ashmem_vmfile_mmap(struct file *file, struct vm_area_struct *vma)
{
	/* do not allow to mmap ashmem backing shmem file directly */
	return -EPERM;
}

static unsigned long
ashmem_vmfile_get_unmapped_area(struct file *file, unsigned long addr,
				unsigned long len, unsigned long pgoff,
				unsigned long flags)
{
	return mm_get_unmapped_area(file, addr, len, pgoff, flags);
}

static int ashmem_file_setup(struct ashmem_area *asma,
			     struct vm_area_struct *vma)
{
	static struct file_operations vmfile_fops;
	static DEFINE_SPINLOCK(vmfile_fops_lock);
	const char *name = ASHMEM_NAME_DEF;
	struct file *vmfile;

	lockdep_assert_held(&asma->lock);

	if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0')
		name = asma->name;

	/* ... and allocate the backing shmem file */
	vmfile = shmem_file_setup(name, asma->size, vma->flags);
	if (IS_ERR(vmfile))
		return PTR_ERR(vmfile);

	vmfile->f_mode |= FMODE_LSEEK;
	lockdep_set_class(&file_inode(vmfile)->i_rwsem,
			  &backing_shmem_inode_class);

	/*
	 * Override mmap operation of the vmfile so that it can't be
	 * remapped which would lead to creation of a new vma with no
	 * asma permission checks. Clear mmap_prepare inherited from shmem
	 * so can_mmap_file() does not warn on both hooks being set.
	 * Override get_unmapped_area as well to prevent VM_BUG_ON check
	 * for f_ops modification.
	 */
	if (!smp_load_acquire(&vmfile_fops.mmap)) {
		spin_lock(&vmfile_fops_lock);
		if (!vmfile_fops.mmap) {
			vmfile_fops = *vmfile->f_op;
			vmfile_fops.mmap_prepare = NULL;
			vmfile_fops.get_unmapped_area =
				ashmem_vmfile_get_unmapped_area;
			smp_store_release(&vmfile_fops.mmap,
					  ashmem_vmfile_mmap);
		}
		spin_unlock(&vmfile_fops_lock);
	}
	vmfile->f_op = &vmfile_fops;

	smp_store_release(&asma->file, vmfile);
	return 0;
}

static int ashmem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ashmem_area *asma = file->private_data;
	struct file *vmfile;
	unsigned long prot_mask;
	size_t size;

	vmfile = smp_load_acquire(&asma->file);
	if (unlikely(!vmfile)) {
		int ret = 0;

		mutex_lock(&asma->lock);
		/* user needs to SET_SIZE before mapping */
		size = asma->size;
		if (unlikely(!size)) {
			ret = -EINVAL;
			goto out_unlock;
		}

		/* requested mapping size larger than object size */
		if (unlikely(vma->vm_end - vma->vm_start > PAGE_ALIGN(size))) {
			ret = -EINVAL;
			goto out_unlock;
		}

		/* requested protection bits must match our allowed protection mask */
		prot_mask = asma->prot_mask;
		if (unlikely((vma->vm_flags & ~calc_vm_prot_bits(prot_mask, 0)) &
			     calc_vm_prot_bits(PROT_MASK, 0))) {
			ret = -EPERM;
			goto out_unlock;
		}
		vm_flags_clear(vma, calc_vm_may_flags(~prot_mask));

		if (!asma->file)
			ret = ashmem_file_setup(asma, vma);
		vmfile = asma->file;
out_unlock:
		mutex_unlock(&asma->lock);
		if (ret)
			return ret;
	} else {
		/*
		 * Once asma->file is published, asma->size is immutable and
		 * visible because of the acquire load above.
		 */
		size = READ_ONCE(asma->size);
		if (unlikely(!size))
			return -EINVAL;

		if (unlikely(vma->vm_end - vma->vm_start > PAGE_ALIGN(size)))
			return -EINVAL;

		prot_mask = READ_ONCE(asma->prot_mask);
		if (unlikely((vma->vm_flags & ~calc_vm_prot_bits(prot_mask, 0)) &
			     calc_vm_prot_bits(PROT_MASK, 0)))
			return -EPERM;

		vm_flags_clear(vma, calc_vm_may_flags(~prot_mask));
	}

	if (vma->vm_flags & VM_SHARED) {
		shmem_set_file(vma, vmfile);
	} else {
		vma_set_anonymous(vma);
		vma_set_file(vma, vmfile);
	}

	return 0;
}

static int set_prot_mask(struct ashmem_area *asma, unsigned long prot)
{
	int ret = 0;

	mutex_lock(&asma->lock);

	/* the user can only remove, not add, protection bits */
	if (unlikely((asma->prot_mask & prot) != prot)) {
		ret = -EINVAL;
		goto out;
	}

	/* does the application expect PROT_READ to imply PROT_EXEC? */
	if ((prot & PROT_READ) && (current->personality & READ_IMPLIES_EXEC))
		prot |= PROT_EXEC;

	WRITE_ONCE(asma->prot_mask, prot);

out:
	mutex_unlock(&asma->lock);
	return ret;
}

static int set_name(struct ashmem_area *asma, void __user *name)
{
	char local_name[ASHMEM_NAME_LEN];
	int ret = 0;
	long len;

	/*
	 * Copy from userspace before acquiring asma->lock to avoid a lock
	 * inversion with mmap_lock on a page fault.
	 */
	len = strncpy_from_user(local_name, name, ASHMEM_NAME_LEN);
	if (len < 0)
		return len;
	if (len == ASHMEM_NAME_LEN)
		local_name[ASHMEM_NAME_LEN - 1] = '\0';

	mutex_lock(&asma->lock);
	/* cannot change an existing mapping's name */
	if (asma->file)
		ret = -EINVAL;
	else
		strscpy(asma->name + ASHMEM_NAME_PREFIX_LEN, local_name,
			ASHMEM_NAME_LEN);
	mutex_unlock(&asma->lock);

	return ret;
}

static int get_name(struct ashmem_area *asma, void __user *name)
{
	char local_name[ASHMEM_NAME_LEN];
	size_t len;

	if (smp_load_acquire(&asma->file)) {
		if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0') {
			len = strlen(asma->name + ASHMEM_NAME_PREFIX_LEN) + 1;
			memcpy(local_name, asma->name + ASHMEM_NAME_PREFIX_LEN,
			       len);
		} else {
			len = sizeof(ASHMEM_NAME_DEF);
			memcpy(local_name, ASHMEM_NAME_DEF, len);
		}
	} else {
		mutex_lock(&asma->lock);
		if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0') {
			len = strlen(asma->name + ASHMEM_NAME_PREFIX_LEN) + 1;
			memcpy(local_name, asma->name + ASHMEM_NAME_PREFIX_LEN,
			       len);
		} else {
			len = sizeof(ASHMEM_NAME_DEF);
			memcpy(local_name, ASHMEM_NAME_DEF, len);
		}
		mutex_unlock(&asma->lock);
	}

	return copy_to_user(name, local_name, len) ? -EFAULT : 0;
}

static int get_file_id(struct ashmem_area *asma, unsigned long *ino_ptr)
{
	struct file *vmfile = smp_load_acquire(&asma->file);

	if (!vmfile)
		return -EINVAL;

	*ino_ptr = file_inode(vmfile)->i_ino;
	return 0;
}

static long ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;
	unsigned long ino;
	long ret = -ENOTTY;

	switch (cmd) {
	case ASHMEM_SET_NAME:
		ret = set_name(asma, (void __user *)arg);
		break;
	case ASHMEM_GET_NAME:
		ret = get_name(asma, (void __user *)arg);
		break;
	case ASHMEM_SET_SIZE:
		ret = -EINVAL;
		mutex_lock(&asma->lock);
		if (!asma->file) {
			ret = 0;
			WRITE_ONCE(asma->size, (size_t)arg);
		}
		mutex_unlock(&asma->lock);
		break;
	case ASHMEM_GET_SIZE:
		ret = READ_ONCE(asma->size);
		break;
	case ASHMEM_SET_PROT_MASK:
		ret = set_prot_mask(asma, arg);
		break;
	case ASHMEM_GET_PROT_MASK:
		ret = READ_ONCE(asma->prot_mask);
		break;
	case ASHMEM_PIN:
	case ASHMEM_UNPIN: {
		struct ashmem_pin pin;

		if (copy_from_user(&pin, (void __user *)arg, sizeof(pin)))
			ret = -EFAULT;
		else
			ret = (cmd == ASHMEM_PIN) ? ASHMEM_NOT_PURGED : 0;
		break;
	}
	case ASHMEM_GET_PIN_STATUS:
		ret = ASHMEM_IS_PINNED;
		break;
	case ASHMEM_PURGE_ALL_CACHES:
		ret = capable(CAP_SYS_ADMIN) ? 0 : -EPERM;
		break;
	case ASHMEM_GET_FILE_ID:
		ret = get_file_id(asma, &ino);
		if (ret)
			break;

		ret = put_user(ino, (unsigned long __user *)arg) ? -EFAULT : 0;
		break;
	}

	return ret;
}

/* support of 32bit userspace on 64bit platforms */
#ifdef CONFIG_COMPAT
static long compat_ashmem_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;
	unsigned long ino;
	long ret;

	switch (cmd) {
	case COMPAT_ASHMEM_SET_SIZE:
		cmd = ASHMEM_SET_SIZE;
		break;
	case COMPAT_ASHMEM_SET_PROT_MASK:
		cmd = ASHMEM_SET_PROT_MASK;
		break;
	case COMPAT_ASHMEM_GET_FILE_ID:
		ret = get_file_id(asma, &ino);
		if (ret)
			return ret;

		return put_user((compat_uptr_t)ino,
				(compat_uptr_t __user *)compat_ptr(arg)) ? -EFAULT : 0;
	}
	return ashmem_ioctl(file, cmd, arg);
}
#endif

#ifdef CONFIG_PROC_FS
static void ashmem_show_fdinfo(struct seq_file *m, struct file *file)
{
	struct ashmem_area *asma = file->private_data;
	struct file *vmfile = smp_load_acquire(&asma->file);
	char local_name[ASHMEM_NAME_LEN];
	bool has_name = false;

	if (vmfile) {
		seq_printf(m, "inode:\t%llu\n", file_inode(vmfile)->i_ino);
		if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0')
			seq_printf(m, "name:\t%s\n",
				   asma->name + ASHMEM_NAME_PREFIX_LEN);
	} else {
		mutex_lock(&asma->lock);
		if (asma->name[ASHMEM_NAME_PREFIX_LEN] != '\0') {
			strscpy(local_name, asma->name + ASHMEM_NAME_PREFIX_LEN,
				sizeof(local_name));
			has_name = true;
		}
		mutex_unlock(&asma->lock);
		if (has_name)
			seq_printf(m, "name:\t%s\n", local_name);
	}

	seq_printf(m, "size:\t%zu\n", READ_ONCE(asma->size));
}
#endif

static const struct file_operations ashmem_fops = {
	.owner = THIS_MODULE,
	.open = ashmem_open,
	.release = ashmem_release,
	.read_iter = ashmem_read_iter,
	.llseek = ashmem_llseek,
	.mmap = ashmem_mmap,
	.unlocked_ioctl = ashmem_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ashmem_ioctl,
#endif
#ifdef CONFIG_PROC_FS
	.show_fdinfo = ashmem_show_fdinfo,
#endif
};

static struct miscdevice ashmem_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ashmem",
	.fops = &ashmem_fops,
};

/**
 * is_ashmem_file() - Indicates whether a given file structure belongs to an ashmem file.
 * @file: A pointer to the file structure being inspected.
 *
 * Return: true if @file is an ashmem file, false otherwise.
 */
bool is_ashmem_file(struct file *file)
{
	return file && file->f_op == &ashmem_fops;
}
EXPORT_SYMBOL_GPL(is_ashmem_file);

/**
 * ashmem_area_name() - Provides the name of a region associated with a given ashmem file.
 * @file: A pointer to the file structure being inspected.
 * @name: A pointer to a buffer of at least ASHMEM_FULL_NAME_LEN + 1 (for the NULL terminator).
 *
 * This function populates @name with the name of a given ashmem file. If the name has not been
 * set yet, the buffer is populated with "dev/ashmem". Otherwise, it is populated with
 * "dev/ashmem/name". If the file is not an ashmem file, -EINVAL is returned and the buffer is
 * not touched.
 *
 * Return: 0 on success, -EINVAL otherwise.
 */
int ashmem_area_name(struct file *file, char *name)
{
	struct ashmem_area *asma;

	if (!is_ashmem_file(file) || !name)
		return -EINVAL;

	asma = file->private_data;
	if (smp_load_acquire(&asma->file)) {
		strscpy(name, asma->name, ASHMEM_FULL_NAME_LEN);
	} else {
		mutex_lock(&asma->lock);
		strscpy(name, asma->name, ASHMEM_FULL_NAME_LEN);
		mutex_unlock(&asma->lock);
	}

	/*
	 * If the name hasn't been set, strip the trailing '/' so the result
	 * matches the default "dev/ashmem" name.
	 */
	if (name[ASHMEM_NAME_PREFIX_LEN] == '\0')
		name[ASHMEM_NAME_PREFIX_LEN - 1] = '\0';

	return 0;
}
EXPORT_SYMBOL_GPL(ashmem_area_name);

/**
 * ashmem_area_size() - Provides the size of a region associated with a given ashmem file.
 * @file: A pointer to the file structure being inspected.
 *
 * Return: The size of the region if the file is an ashmem buffer, or 0 otherwise.
 */
long ashmem_area_size(struct file *file)
{
	struct ashmem_area *asma;

	if (!is_ashmem_file(file))
		return 0;

	asma = file->private_data;
	return READ_ONCE(asma->size);
}
EXPORT_SYMBOL_GPL(ashmem_area_size);

/**
 * ashmem_area_vmfile() - Provides a pointer to the shmem file structure for an ashmem file.
 * @file: A pointer to the file structure being inspected.
 *
 * Returns a pointer to the underlying shmem file structure for an ashmem file, with its reference
 * count elevated by 1. It is the caller's responsibility to decrement this reference by invoking
 * fput() on the return value of this function if it is not NULL. If the given file is not an ashmem
 * file, then NULL is returned.
 *
 * Return: Elevated reference to the backing shmem file, or NULL.
 */
struct file *ashmem_area_vmfile(struct file *file)
{
	struct ashmem_area *asma;
	struct file *vmfile;

	if (!is_ashmem_file(file))
		return NULL;

	asma = file->private_data;
	vmfile = smp_load_acquire(&asma->file);
	return vmfile ? get_file(vmfile) : NULL;
}
EXPORT_SYMBOL_GPL(ashmem_area_vmfile);

static int __init ashmem_init(void)
{
	int ret;

	ashmem_area_cachep = kmem_cache_create("ashmem_area_cache",
					       sizeof(struct ashmem_area),
					       0, 0, NULL);
	if (unlikely(!ashmem_area_cachep)) {
		pr_err("failed to create slab cache\n");
		return -ENOMEM;
	}

	ret = misc_register(&ashmem_misc);
	if (unlikely(ret)) {
		pr_err("failed to register misc device!\n");
		kmem_cache_destroy(ashmem_area_cachep);
		return ret;
	}

	pr_info("initialized\n");
	return 0;
}
device_initcall(ashmem_init);
