// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Google LLC
 *
 * Selftests for the Android BPF FD Loader driver (/dev/android_bpf_loader).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <unistd.h>
#include <linux/bpf.h>
#include <linux/capability.h>
#include <linux/elf.h>
#include <linux/filter.h>
#include <linux/pidfd.h>
#include <linux/android/bpf_fd_loader.h>

#ifndef PIDFD_THREAD
#define PIDFD_THREAD O_EXCL
#endif

#include "kselftest_harness.h"
#include "test_loader_lskel.h"

#define BPF_LD_MAP_IDX_VALUE(DST, MAP_IDX, VALUE_OFF) \
	BPF_LD_IMM64_RAW_FULL(DST, BPF_PSEUDO_MAP_IDX_VALUE, 0, 0, MAP_IDX, VALUE_OFF)

struct test_ctx {
	struct bpf_loader_ctx hdr;
	__u32 magic;
	__u32 result;
};

static const char shstrtab_data[] = "\0__loader.prog\0__loader.map\0license\0.shstrtab";
#define SHSTRTAB_PROG_OFF 1
#define SHSTRTAB_MAP_OFF 15
#define SHSTRTAB_LICENSE_OFF 28
#define SHSTRTAB_SHSTRTAB_OFF 36

struct elf_builder_opts {
	const void *insns;
	size_t insns_sz;
	const void *map_data;
	size_t map_data_sz;
	const char *license;
	size_t license_sz;
	bool omit_prog;
	bool omit_map;
	bool omit_license;
	bool corrupt_magic;
	bool corrupt_machine;
	bool corrupt_class;
	bool corrupt_endianness;
	bool corrupt_type;
	bool corrupt_shentsize;
	bool corrupt_shstrndx;
	bool corrupt_shoff_align;
	bool empty_map;
	bool empty_license;
	bool duplicate_prog;
};

static inline size_t align8(size_t n)
{
	return (n + 7) & ~((size_t)7);
}

static int create_loader_elf_ex(const struct elf_builder_opts *opts)
{
	Elf64_Shdr sechdrs[16];
	size_t shnum = 0;
	size_t cur_off = sizeof(Elf64_Ehdr);

	memset(sechdrs, 0, sizeof(sechdrs));

	/* Section 0: SHT_NULL */
	shnum++;

	/* Section 1: __loader.prog */
	size_t prog_idx = 0;
	size_t prog_off = 0;
	size_t prog_sz = 0;

	if (!opts->omit_prog && opts->insns && opts->insns_sz > 0) {
		prog_idx = shnum++;
		prog_off = align8(cur_off);
		prog_sz = opts->insns_sz;
		cur_off = prog_off + prog_sz;

		sechdrs[prog_idx].sh_name = SHSTRTAB_PROG_OFF;
		sechdrs[prog_idx].sh_type = SHT_PROGBITS;
		sechdrs[prog_idx].sh_flags = SHF_ALLOC | SHF_EXECINSTR;
		sechdrs[prog_idx].sh_offset = prog_off;
		sechdrs[prog_idx].sh_size = prog_sz;
		sechdrs[prog_idx].sh_addralign = 8;

		if (opts->duplicate_prog) {
			size_t dup_idx = shnum++;

			sechdrs[dup_idx] = sechdrs[prog_idx];
		}
	}

	/* Section 2: __loader.map */
	size_t map_idx = 0;
	size_t map_off = 0;
	size_t map_sz = 0;

	if (!opts->omit_map && !opts->empty_map && opts->map_data && opts->map_data_sz > 0) {
		map_idx = shnum++;
		map_off = align8(cur_off);
		map_sz = opts->map_data_sz;
		cur_off = map_off + map_sz;

		sechdrs[map_idx].sh_name = SHSTRTAB_MAP_OFF;
		sechdrs[map_idx].sh_type = SHT_PROGBITS;
		sechdrs[map_idx].sh_flags = SHF_ALLOC;
		sechdrs[map_idx].sh_offset = map_off;
		sechdrs[map_idx].sh_size = map_sz;
		sechdrs[map_idx].sh_addralign = 8;
	} else if (opts->empty_map) {
		map_idx = shnum++;
		map_off = align8(cur_off);
		map_sz = 0;

		sechdrs[map_idx].sh_name = SHSTRTAB_MAP_OFF;
		sechdrs[map_idx].sh_type = SHT_PROGBITS;
		sechdrs[map_idx].sh_flags = SHF_ALLOC;
		sechdrs[map_idx].sh_offset = map_off;
		sechdrs[map_idx].sh_size = 0;
		sechdrs[map_idx].sh_addralign = 8;
	}

	/* Section 3: license */
	size_t lic_idx = 0;
	size_t lic_off = 0;
	size_t lic_sz = 0;

	if (!opts->omit_license && !opts->empty_license && opts->license && opts->license_sz > 0) {
		lic_idx = shnum++;
		lic_off = align8(cur_off);
		lic_sz = opts->license_sz;
		cur_off = lic_off + lic_sz;

		sechdrs[lic_idx].sh_name = SHSTRTAB_LICENSE_OFF;
		sechdrs[lic_idx].sh_type = SHT_PROGBITS;
		sechdrs[lic_idx].sh_flags = 0;
		sechdrs[lic_idx].sh_offset = lic_off;
		sechdrs[lic_idx].sh_size = lic_sz;
		sechdrs[lic_idx].sh_addralign = 1;
	} else if (opts->empty_license) {
		lic_idx = shnum++;
		lic_off = align8(cur_off);
		lic_sz = 0;

		sechdrs[lic_idx].sh_name = SHSTRTAB_LICENSE_OFF;
		sechdrs[lic_idx].sh_type = SHT_PROGBITS;
		sechdrs[lic_idx].sh_flags = 0;
		sechdrs[lic_idx].sh_offset = lic_off;
		sechdrs[lic_idx].sh_size = 0;
		sechdrs[lic_idx].sh_addralign = 1;
	}

	/* Section 4: .shstrtab */
	size_t shstr_idx = shnum++;
	size_t shstr_off = align8(cur_off);
	size_t shstr_sz = sizeof(shstrtab_data);

	cur_off = shstr_off + shstr_sz;

	sechdrs[shstr_idx].sh_name = SHSTRTAB_SHSTRTAB_OFF;
	sechdrs[shstr_idx].sh_type = SHT_STRTAB;
	sechdrs[shstr_idx].sh_flags = 0;
	sechdrs[shstr_idx].sh_offset = shstr_off;
	sechdrs[shstr_idx].sh_size = shstr_sz;
	sechdrs[shstr_idx].sh_addralign = 1;

	size_t sh_table_off = opts->corrupt_shoff_align ? (align8(cur_off) + 1) : align8(cur_off);
	size_t total_file_sz = sh_table_off + shnum * sizeof(Elf64_Shdr);

	char *buf = calloc(1, total_file_sz);

	if (!buf)
		return -1;

	Elf64_Ehdr *ehdr = (Elf64_Ehdr *)buf;

	ehdr->e_ident[EI_MAG0] = opts->corrupt_magic ? 0 : ELFMAG0;
	ehdr->e_ident[EI_MAG1] = ELFMAG1;
	ehdr->e_ident[EI_MAG2] = ELFMAG2;
	ehdr->e_ident[EI_MAG3] = ELFMAG3;
	ehdr->e_ident[EI_CLASS] = opts->corrupt_class ? ELFCLASS32 : ELFCLASS64;
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
	ehdr->e_ident[EI_DATA] = opts->corrupt_endianness ? ELFDATA2MSB : ELFDATA2LSB;
#else
	ehdr->e_ident[EI_DATA] = opts->corrupt_endianness ? ELFDATA2LSB : ELFDATA2MSB;
#endif
	ehdr->e_ident[EI_VERSION] = EV_CURRENT;
	ehdr->e_type = opts->corrupt_type ? ET_EXEC : ET_REL;
	ehdr->e_machine = opts->corrupt_machine ? EM_NONE : EM_BPF;
	ehdr->e_version = EV_CURRENT;
	ehdr->e_shoff = sh_table_off;
	ehdr->e_ehsize = sizeof(Elf64_Ehdr);
	ehdr->e_shentsize = opts->corrupt_shentsize ? sizeof(Elf64_Shdr) + 4 : sizeof(Elf64_Shdr);
	ehdr->e_shnum = shnum;
	ehdr->e_shstrndx = opts->corrupt_shstrndx ? (shnum + 1) : shstr_idx;

	if (prog_idx)
		memcpy(buf + prog_off, opts->insns, prog_sz);
	if (map_idx && map_sz > 0)
		memcpy(buf + map_off, opts->map_data, map_sz);
	if (lic_idx && lic_sz > 0)
		memcpy(buf + lic_off, opts->license, lic_sz);

	memcpy(buf + shstr_off, shstrtab_data, shstr_sz);
	memcpy(buf + sh_table_off, sechdrs, shnum * sizeof(Elf64_Shdr));

	int fd = memfd_create("loader_elf", 0);

	if (fd < 0) {
		free(buf);
		return -1;
	}

	ssize_t written = write(fd, buf, total_file_sz);

	free(buf);

	if (written != (ssize_t)total_file_sz) {
		close(fd);
		return -1;
	}

	lseek(fd, 0, SEEK_SET);
	return fd;
}

static int create_valid_loader_elf(const void *insns, size_t insns_sz,
				   const void *map_data, size_t map_data_sz,
				   const char *license, size_t license_sz)
{
	struct elf_builder_opts opts = {
		.insns = insns,
		.insns_sz = insns_sz,
		.map_data = map_data,
		.map_data_sz = map_data_sz,
		.license = license,
		.license_sz = license_sz,
	};
	return create_loader_elf_ex(&opts);
}

static const struct bpf_insn noop_insns[] = {
	BPF_MOV64_IMM(BPF_REG_0, 0),
	BPF_EXIT_INSN(),
};

static const char default_map_data[] = "data";
static const char default_license[] = "GPL";

static struct elf_builder_opts default_elf_opts(void)
{
	return (struct elf_builder_opts) {
		.insns = noop_insns,
		.insns_sz = sizeof(noop_insns),
		.map_data = default_map_data,
		.map_data_sz = sizeof(default_map_data),
		.license = default_license,
		.license_sz = sizeof(default_license),
	};
}

static int create_noop_loader_elf(void)
{
	struct elf_builder_opts opts = default_elf_opts();

	return create_loader_elf_ex(&opts);
}

FIXTURE(loader) {
	int dev_fd;
};

FIXTURE_SETUP(loader)
{
	self->dev_fd = open("/dev/android_bpf_loader", O_RDWR);
	if (self->dev_fd < 0) {
		if (errno == ENOENT || errno == ENODEV)
			SKIP(return, "/dev/android_bpf_loader device not found");
		if (errno == EACCES || errno == EPERM)
			SKIP(return, "Permission denied opening /dev/android_bpf_loader");
		ASSERT_GE(self->dev_fd, 0);
	}
}

FIXTURE_TEARDOWN(loader)
{
	if (self->dev_fd >= 0)
		close(self->dev_fd);
}

TEST_F(loader, ioctl_invalid_cmd)
{
	struct android_bpf_fd_loader_arg arg = { 0 };
	const unsigned long bad_cmds[] = {
		_IO(ANDROID_BPF_FD_LOADER_MAGIC, 99),
		_IOR(ANDROID_BPF_FD_LOADER_MAGIC, 1, struct android_bpf_fd_loader_arg),
		_IOW(ANDROID_BPF_FD_LOADER_MAGIC, 1, struct android_bpf_fd_loader_arg),
		_IOWR(0xBE, 1, struct android_bpf_fd_loader_arg),
	};

	for (size_t i = 0; i < ARRAY_SIZE(bad_cmds); i++) {
		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, bad_cmds[i], &arg), -1);
		ASSERT_EQ(errno, ENOTTY);
	}
}

TEST_F(loader, invalid_loader_fd)
{
	struct test_ctx ctx = { 0 };
	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = -1,
		.ctx_size = sizeof(ctx),
		.prog_retval = -123,
		.ctx = (uintptr_t)&ctx,
	};

	/* Negative fd fails with EINVAL and resets prog_retval */
	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	ASSERT_EQ(errno, EINVAL);
	ASSERT_EQ(arg.prog_retval, 0);

	/* Closed fd fails with EBADF */
	int closed_fd = memfd_create("closed", 0);

	ASSERT_GE(closed_fd, 0);
	close(closed_fd);

	arg.loader_fd = closed_fd;
	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	ASSERT_EQ(errno, EBADF);
}

TEST_F(loader, invalid_args)
{
	struct test_ctx ctx = { 0 };
	int elf_fd = create_noop_loader_elf();

	ASSERT_GE(elf_fd, 0);

	/* Zero and oversized ctx_size fail with EINVAL */
	const __u32 bad_sizes[] = { 0, 65536U };

	for (size_t i = 0; i < ARRAY_SIZE(bad_sizes); i++) {
		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.ctx_size = bad_sizes[i],
			.ctx = (uintptr_t)&ctx,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
		ASSERT_EQ(errno, EINVAL);
	}

	/* Invalid ctx pointer fails with EFAULT in both default and opt-in modes */
	const __u32 ptr_flags[] = { 0, ANDROID_BPF_FD_LOADER_F_LOADER_CTX };

	for (size_t i = 0; i < ARRAY_SIZE(ptr_flags); i++) {
		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.flags = ptr_flags[i],
			.ctx_size = sizeof(ctx),
			.ctx = 0x1,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
		ASSERT_EQ(errno, EFAULT);
	}

	/* Unknown option flags fail with EINVAL and reset prog_retval */
	const __u32 invalid_flags[] = {
		1U << 1,
		ANDROID_BPF_FD_LOADER_F_LOADER_CTX | (1U << 1),
		1U << 31,
		0xffffffffU,
	};

	for (size_t i = 0; i < ARRAY_SIZE(invalid_flags); i++) {
		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.flags = invalid_flags[i],
			.ctx_size = sizeof(ctx),
			.prog_retval = -123,
			.ctx = (uintptr_t)&ctx,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
		ASSERT_EQ(errno, EINVAL);
		ASSERT_EQ(arg.prog_retval, 0);
	}

	close(elf_fd);
}

TEST_F(loader, extensible_ioctl_arg_size)
{
	struct bpf_insn insns[] = {
		BPF_ST_MEM(BPF_W, BPF_REG_1, offsetof(struct test_ctx, result), 0x11223344),
		BPF_MOV64_IMM(BPF_REG_0, 7),
		BPF_EXIT_INSN(),
	};
	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     default_map_data, sizeof(default_map_data),
					     default_license, sizeof(default_license));
	ASSERT_GE(elf_fd, 0);

	/* Undersized struct (< ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 == 24) fails with EINVAL */
	unsigned char small_buf[ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 - 1] = { 0 };
	const unsigned long small_cmds[] = {
		_IOC(_IOC_READ | _IOC_WRITE, ANDROID_BPF_FD_LOADER_MAGIC, 1, 16),
		_IOC(_IOC_READ | _IOC_WRITE, ANDROID_BPF_FD_LOADER_MAGIC, 1,
		     ANDROID_BPF_FD_LOADER_ARG_SIZE_VER0 - 1),
	};

	for (size_t i = 0; i < ARRAY_SIZE(small_cmds); i++) {
		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, small_cmds[i], small_buf), -1);
		ASSERT_EQ(errno, EINVAL);
	}

	/* Larger struct (> ksize, spanning multiple 64-byte tail chunks) with zero tail succeeds */
	struct future_arg {
		struct android_bpf_fd_loader_arg base;
		__u8 extra[136];
	};
	_Static_assert(sizeof(struct future_arg) == 160, "unexpected future_arg size");

	unsigned long future_cmd = _IOWR(ANDROID_BPF_FD_LOADER_MAGIC, 1, struct future_arg);
	struct test_ctx ctx = { 0 };
	struct future_arg farg = {
		.base = {
			.loader_fd = elf_fd,
			.ctx_size = sizeof(ctx),
			.ctx = (uintptr_t)&ctx,
		},
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, future_cmd, &farg), 0);
	ASSERT_EQ(farg.base.prog_retval, 7);
	ASSERT_EQ(ctx.result, 0x11223344U);

	/* Larger struct with non-zero byte at start of tail fails with E2BIG */
	farg.base.prog_retval = -99;
	farg.extra[0] = 1;
	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, future_cmd, &farg), -1);
	ASSERT_EQ(errno, E2BIG);
	ASSERT_EQ(farg.base.prog_retval, -99);

	/* Larger struct with non-zero byte at end of multi-chunk tail fails with E2BIG */
	farg.extra[0] = 0;
	farg.extra[sizeof(farg.extra) - 1] = 0x80;
	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, future_cmd, &farg), -1);
	ASSERT_EQ(errno, E2BIG);

	/* Oversized struct (> PAGE_SIZE, if representable in _IOC_SIZE) fails with E2BIG */
	long page_size = sysconf(_SC_PAGESIZE);

	if (page_size > 0 && (size_t)page_size + 8 <= _IOC_SIZEMASK) {
		unsigned long huge_cmd = _IOC(_IOC_READ | _IOC_WRITE,
					      ANDROID_BPF_FD_LOADER_MAGIC, 1,
					      (unsigned long)page_size + 8);
		void *huge_buf = calloc(1, (size_t)page_size + 8);

		ASSERT_NE(huge_buf, NULL);
		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, huge_cmd, huge_buf), -1);
		ASSERT_EQ(errno, E2BIG);
		free(huge_buf);
	}

	close(elf_fd);
}

TEST_F(loader, default_ignores_ctx_input)
{
	/*
	 * Verify that by default (flags == 0), the kernel zero-initializes the entire
	 * context buffer without reading userspace @ctx: read the first 32 bytes in
	 * the loader program and return non-zero if any byte is non-zero.
	 */
	struct bpf_insn insns[] = {
		BPF_LDX_MEM(BPF_DW, BPF_REG_2, BPF_REG_1, 0),
		BPF_LDX_MEM(BPF_DW, BPF_REG_3, BPF_REG_1, 8),
		BPF_ALU64_REG(BPF_OR, BPF_REG_2, BPF_REG_3),
		BPF_LDX_MEM(BPF_DW, BPF_REG_3, BPF_REG_1, 16),
		BPF_ALU64_REG(BPF_OR, BPF_REG_2, BPF_REG_3),
		BPF_LDX_MEM(BPF_DW, BPF_REG_3, BPF_REG_1, 24),
		BPF_ALU64_REG(BPF_OR, BPF_REG_2, BPF_REG_3),
		BPF_JMP_IMM(BPF_JEQ, BPF_REG_2, 0, 2),
		BPF_MOV64_IMM(BPF_REG_0, -EIO),
		BPF_EXIT_INSN(),
		BPF_ST_MEM(BPF_W, BPF_REG_1, offsetof(struct test_ctx, result), 0x55aa55aa),
		BPF_MOV64_IMM(BPF_REG_0, 0),
		BPF_EXIT_INSN(),
	};
	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     default_map_data, sizeof(default_map_data),
					     default_license, sizeof(default_license));
	ASSERT_GE(elf_fd, 0);

	char log_buf[4096] = { 0 };
	struct test_ctx ctx = {
		.hdr = {
			.sz = 0xdeadbeef, /* invalid sz, ignored when F_LOADER_CTX unset */
			.flags = 1,       /* BPF_SKEL_KERNEL, ignored when F_LOADER_CTX unset */
			.log_level = 1,
			.log_size = sizeof(log_buf),
			.log_buf = (uintptr_t)log_buf,
		},
		.magic = 0xdeadbeef,
		.result = 0,
	};
	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.flags = 0,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), 0);
	ASSERT_EQ(arg.prog_retval, 0);
	ASSERT_EQ(ctx.result, 0x55aa55aaU);
	ASSERT_EQ(ctx.hdr.sz, 0U);
	ASSERT_EQ(ctx.hdr.flags, 0U);
	ASSERT_EQ(ctx.magic, 0U);
	ASSERT_EQ(strlen(log_buf), 0U);

	/* Under default mode, ctx_size < 24 is also allowed if max_ctx_offset fits */
	int noop_fd = create_noop_loader_elf();

	ASSERT_GE(noop_fd, 0);
	unsigned char small_ctx[16];

	memset(small_ctx, 0xab, sizeof(small_ctx));
	struct android_bpf_fd_loader_arg small_arg = {
		.loader_fd = noop_fd,
		.flags = 0,
		.ctx_size = sizeof(small_ctx),
		.ctx = (uintptr_t)small_ctx,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &small_arg), 0);
	ASSERT_EQ(small_arg.prog_retval, 0);
	for (size_t i = 0; i < sizeof(small_ctx); i++)
		ASSERT_EQ(small_ctx[i], 0);

	close(noop_fd);
	close(elf_fd);
}

TEST_F(loader, invalid_ctx_header)
{
	int elf_fd = create_noop_loader_elf();

	ASSERT_GE(elf_fd, 0);

	const struct {
		__u32 ctx_size;
		__u32 hdr_sz;
		__u32 hdr_flags;
	} cases[] = {
		/* Undersized ctx_size (23 == sizeof(struct bpf_loader_ctx) - 1) */
		{ .ctx_size = sizeof(struct bpf_loader_ctx) - 1,
		  .hdr_sz = sizeof(struct bpf_loader_ctx) - 1, .hdr_flags = 0 },
		/* Non-zero bpf_loader_ctx.flags */
		{ .ctx_size = sizeof(struct test_ctx), .hdr_sz = sizeof(struct test_ctx),
		  .hdr_flags = 1 },
		/* Mismatched bpf_loader_ctx.sz != arg.ctx_size */
		{ .ctx_size = sizeof(struct test_ctx), .hdr_sz = sizeof(struct test_ctx) - 4,
		  .hdr_flags = 0 },
	};

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct test_ctx ctx = {
			.hdr.sz = cases[i].hdr_sz,
			.hdr.flags = cases[i].hdr_flags,
		};
		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.flags = ANDROID_BPF_FD_LOADER_F_LOADER_CTX,
			.ctx_size = cases[i].ctx_size,
			.ctx = (uintptr_t)&ctx,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
		ASSERT_EQ(errno, EINVAL);
	}

	close(elf_fd);
}

TEST_F(loader, invalid_elf_header)
{
	struct test_ctx ctx = { 0 };

	/* Non-ELF garbage bytes */
	int garbage_fd = memfd_create("garbage", 0);

	ASSERT_GE(garbage_fd, 0);
	static const char garbage[] = "This is not a valid ELF file header or binary.";

	ASSERT_EQ(write(garbage_fd, garbage, sizeof(garbage)), (ssize_t)sizeof(garbage));
	lseek(garbage_fd, 0, SEEK_SET);
	struct android_bpf_fd_loader_arg garg = {
		.loader_fd = garbage_fd,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &garg), -1);
	ASSERT_EQ(errno, ENOEXEC);
	close(garbage_fd);

	/* Corrupt individual ELF64 header fields */
	const struct {
		const char *name;
		size_t flag_off;
	} cases[] = {
		{ "magic", offsetof(struct elf_builder_opts, corrupt_magic) },
		{ "class32", offsetof(struct elf_builder_opts, corrupt_class) },
		{ "endianness", offsetof(struct elf_builder_opts, corrupt_endianness) },
		{ "shentsize", offsetof(struct elf_builder_opts, corrupt_shentsize) },
		{ "shstrndx", offsetof(struct elf_builder_opts, corrupt_shstrndx) },
		{ "machine", offsetof(struct elf_builder_opts, corrupt_machine) },
		{ "type", offsetof(struct elf_builder_opts, corrupt_type) },
		{ "unaligned_shoff", offsetof(struct elf_builder_opts, corrupt_shoff_align) },
	};

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct elf_builder_opts opts = default_elf_opts();

		*(bool *)((char *)&opts + cases[i].flag_off) = true;
		int elf_fd = create_loader_elf_ex(&opts);

		ASSERT_GE(elf_fd, 0) TH_LOG("case=%s", cases[i].name);
		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.ctx_size = sizeof(ctx),
			.ctx = (uintptr_t)&ctx,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1)
			TH_LOG("case=%s", cases[i].name);
		ASSERT_EQ(errno, ENOEXEC) TH_LOG("case=%s", cases[i].name);
		close(elf_fd);
	}
}

TEST_F(loader, invalid_elf_sections)
{
	struct test_ctx ctx = { 0 };
	static const char unaligned_insns[7] = { 0 };
	static const char raw_license[] = { 'G', 'P', 'L' }; /* no trailing NUL */

	const struct {
		const char *name;
		size_t flag_off;
		const void *insns;
		size_t insns_sz;
		const char *license;
		size_t license_sz;
	} cases[] = {
		{ .name = "missing_prog",
		  .flag_off = offsetof(struct elf_builder_opts, omit_prog) },
		{ .name = "missing_map", .flag_off = offsetof(struct elf_builder_opts, omit_map) },
		{ .name = "missing_license",
		  .flag_off = offsetof(struct elf_builder_opts, omit_license) },
		{ .name = "unaligned_prog",
		  .insns = unaligned_insns, .insns_sz = sizeof(unaligned_insns) },
		{ .name = "empty_map", .flag_off = offsetof(struct elf_builder_opts, empty_map) },
		{ .name = "empty_license",
		  .flag_off = offsetof(struct elf_builder_opts, empty_license) },
		{ .name = "non_null_terminated_license",
		  .license = raw_license, .license_sz = sizeof(raw_license) },
		{ .name = "duplicate_prog",
		  .flag_off = offsetof(struct elf_builder_opts, duplicate_prog) },
	};

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct elf_builder_opts opts = default_elf_opts();

		if (cases[i].flag_off)
			*(bool *)((char *)&opts + cases[i].flag_off) = true;
		if (cases[i].insns) {
			opts.insns = cases[i].insns;
			opts.insns_sz = cases[i].insns_sz;
		}
		if (cases[i].license) {
			opts.license = cases[i].license;
			opts.license_sz = cases[i].license_sz;
		}

		int elf_fd = create_loader_elf_ex(&opts);

		ASSERT_GE(elf_fd, 0) TH_LOG("case=%s", cases[i].name);
		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.ctx_size = sizeof(ctx),
			.ctx = (uintptr_t)&ctx,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1)
			TH_LOG("case=%s", cases[i].name);
		ASSERT_EQ(errno, ENOEXEC) TH_LOG("case=%s", cases[i].name);
		close(elf_fd);
	}
}

TEST_F(loader, basic_load_and_run)
{
	/*
	 * Verify that under ANDROID_BPF_FD_LOADER_F_LOADER_CTX, trailing ctx
	 * bytes past struct bpf_loader_ctx (here `magic`) are zeroed before
	 * loader execution.
	 */
	struct bpf_insn insns[] = {
		BPF_LD_MAP_IDX_VALUE(BPF_REG_2, 0, 0),
		BPF_LDX_MEM(BPF_W, BPF_REG_3, BPF_REG_1, offsetof(struct test_ctx, magic)),
		BPF_JMP_IMM(BPF_JEQ, BPF_REG_3, 0, 2),
		BPF_MOV64_IMM(BPF_REG_0, -EIO),
		BPF_EXIT_INSN(),
		BPF_ST_MEM(BPF_W, BPF_REG_1, offsetof(struct test_ctx, result), 0x12345678),
		BPF_MOV64_IMM(BPF_REG_0, 0),
		BPF_EXIT_INSN(),
	};
	char map_data[] = "hello_loader";
	char log_buf[4096] = { 0 };
	struct test_ctx ctx = {
		.hdr = {
			.sz = sizeof(ctx),
			.log_level = 1,
			.log_size = sizeof(log_buf),
			.log_buf = (uintptr_t)log_buf,
		},
		.magic = 0xdeadbeef,
		.result = 0,
	};

	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     map_data, sizeof(map_data),
					     default_license, sizeof(default_license));
	ASSERT_GE(elf_fd, 0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.flags = ANDROID_BPF_FD_LOADER_F_LOADER_CTX,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), 0);
	ASSERT_EQ(arg.prog_retval, 0);
	ASSERT_EQ(ctx.magic, 0U);
	ASSERT_EQ(ctx.result, 0x12345678);
	EXPECT_GT(strlen(log_buf), 0U);

	close(elf_fd);
}

TEST_F(loader, loader_retvals)
{
	/*
	 * Verify positive return values succeed, regular negative errnos propagate
	 * (> -ERESTARTSYS, i.e. >= -511), and kernel-internal errnos (<= -512)
	 * map to EINVAL while preserving arg.prog_retval.
	 */
	const struct {
		int rv;
		int expected_ret;
		int expected_errno;
	} cases[] = {
		{ 42, 0, 0 },
		{ -EPERM, -1, EPERM },
		{ -511, -1, 511 },
		{ -512, -1, EINVAL },
		{ -516, -1, EINVAL },
		{ -4095, -1, EINVAL },
		{ -5000, -1, EINVAL },
	};

	for (size_t i = 0; i < ARRAY_SIZE(cases); i++) {
		struct bpf_insn insns[] = {
			BPF_MOV64_IMM(BPF_REG_0, cases[i].rv),
			BPF_EXIT_INSN(),
		};
		struct test_ctx ctx = { 0 };
		int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
						     default_map_data, sizeof(default_map_data),
						     default_license, sizeof(default_license));
		ASSERT_GE(elf_fd, 0) TH_LOG("rv=%d", cases[i].rv);

		struct android_bpf_fd_loader_arg arg = {
			.loader_fd = elf_fd,
			.ctx_size = sizeof(ctx),
			.ctx = (uintptr_t)&ctx,
		};

		errno = 0;
		ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg),
			  cases[i].expected_ret) TH_LOG("rv=%d", cases[i].rv);
		if (cases[i].expected_ret < 0)
			ASSERT_EQ(errno, cases[i].expected_errno) TH_LOG("rv=%d", cases[i].rv);
		ASSERT_EQ(arg.prog_retval, cases[i].rv) TH_LOG("rv=%d", cases[i].rv);

		close(elf_fd);
	}
}

TEST_F(loader, loader_closes_device_fd)
{
	int dev_fd = self->dev_fd;
	struct bpf_insn insns[] = {
		BPF_MOV64_REG(BPF_REG_6, BPF_REG_1),
		BPF_MOV64_IMM(BPF_REG_1, dev_fd),
		BPF_EMIT_CALL(BPF_FUNC_sys_close),
		BPF_STX_MEM(BPF_W, BPF_REG_6, BPF_REG_0, offsetof(struct test_ctx, result)),
		BPF_MOV64_IMM(BPF_REG_0, 0),
		BPF_EXIT_INSN(),
	};
	struct test_ctx ctx = { .result = 0xffffffffU };
	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     default_map_data, sizeof(default_map_data),
					     default_license, sizeof(default_license));
	ASSERT_GE(elf_fd, 0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	ASSERT_EQ(ioctl(dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), 0);
	self->dev_fd = -1;
	ASSERT_EQ(arg.prog_retval, 0);
	ASSERT_EQ(ctx.result, 0U);

	/* Device fd was closed by the loader program; verify it is no longer open */
	errno = 0;
	ASSERT_EQ(fcntl(dev_fd, F_GETFD), -1);
	ASSERT_EQ(errno, EBADF);

	close(elf_fd);
}

TEST_F(loader, loader_prog_fd_unpublished_before_run)
{
	/*
	 * Probe the next three free fd slots so this test works even if the
	 * process has a sparse fd table. In a single-threaded process:
	 *   slot0 -> elf_fd (created below)
	 *   slot1 -> transient map_fd (closed before execution)
	 *   slot2 -> transient prog_fd (closed before execution)
	 */
	int slot0 = dup(self->dev_fd);
	int slot1 = dup(self->dev_fd);
	int slot2 = dup(self->dev_fd);

	ASSERT_GE(slot0, 0);
	ASSERT_GE(slot1, 0);
	ASSERT_GE(slot2, 0);
	close(slot2);
	close(slot1);
	close(slot0);

	struct reuse_ctx {
		struct bpf_loader_ctx hdr;
		__s32 close_map_ret;
		__s32 close_prog_ret;
		__s32 map_fd1;
		__s32 map_fd2;
	} ctx = {
		.map_fd1 = -1,
		.map_fd2 = -1,
	};

	union bpf_attr map_attr = { 0 };

	map_attr.map_type = BPF_MAP_TYPE_ARRAY;
	map_attr.key_size = 4;
	map_attr.value_size = 8;
	map_attr.max_entries = 1;
	memcpy(map_attr.map_name, "reused_map", 10);

	struct bpf_insn insns[] = {
		BPF_MOV64_REG(BPF_REG_6, BPF_REG_1),

		/* Both transient map_fd (slot1) and prog_fd (slot2) must already be closed */
		BPF_MOV64_IMM(BPF_REG_1, slot1),
		BPF_EMIT_CALL(BPF_FUNC_sys_close),
		BPF_STX_MEM(BPF_W, BPF_REG_6, BPF_REG_0,
			    offsetof(struct reuse_ctx, close_map_ret)),

		BPF_MOV64_IMM(BPF_REG_1, slot2),
		BPF_EMIT_CALL(BPF_FUNC_sys_close),
		BPF_STX_MEM(BPF_W, BPF_REG_6, BPF_REG_0,
			    offsetof(struct reuse_ctx, close_prog_ret)),

		/* Create map #1 -> takes slot1 */
		BPF_MOV64_IMM(BPF_REG_1, BPF_MAP_CREATE),
		BPF_LD_MAP_IDX_VALUE(BPF_REG_2, 0, 0),
		BPF_MOV64_IMM(BPF_REG_3, sizeof(map_attr)),
		BPF_EMIT_CALL(BPF_FUNC_sys_bpf),
		BPF_STX_MEM(BPF_W, BPF_REG_6, BPF_REG_0, offsetof(struct reuse_ctx, map_fd1)),

		/* Create map #2 -> takes slot2 */
		BPF_MOV64_IMM(BPF_REG_1, BPF_MAP_CREATE),
		BPF_LD_MAP_IDX_VALUE(BPF_REG_2, 0, 0),
		BPF_MOV64_IMM(BPF_REG_3, sizeof(map_attr)),
		BPF_EMIT_CALL(BPF_FUNC_sys_bpf),
		BPF_STX_MEM(BPF_W, BPF_REG_6, BPF_REG_0, offsetof(struct reuse_ctx, map_fd2)),

		BPF_MOV64_IMM(BPF_REG_0, 0),
		BPF_EXIT_INSN(),
	};

	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     &map_attr, sizeof(map_attr),
					     default_license, sizeof(default_license));
	ASSERT_EQ(elf_fd, slot0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), 0);
	ASSERT_EQ(arg.prog_retval, 0);
	ASSERT_EQ(ctx.close_map_ret, -EBADF);
	ASSERT_EQ(ctx.close_prog_ret, -EBADF);
	ASSERT_EQ(ctx.map_fd1, slot1);
	ASSERT_EQ(ctx.map_fd2, slot2);

	/* Verify driver cleanup did not close the newly created map at slot2 */
	struct bpf_map_info minfo = { 0 };
	union bpf_attr info_attr = { 0 };

	info_attr.info.bpf_fd = ctx.map_fd2;
	info_attr.info.info_len = sizeof(minfo);
	info_attr.info.info = (uintptr_t)&minfo;
	ASSERT_EQ(syscall(__NR_bpf, BPF_OBJ_GET_INFO_BY_FD, &info_attr, sizeof(info_attr)), 0);
	EXPECT_STREQ("reused_map", minfo.name);

	close(ctx.map_fd1);
	close(ctx.map_fd2);
	close(elf_fd);
}

TEST_F(loader, out_of_bounds_fd_array_idx)
{
	struct bpf_insn insns[] = {
		BPF_LD_MAP_IDX_VALUE(BPF_REG_2, 1, 0),
		BPF_MOV64_IMM(BPF_REG_0, 0),
		BPF_EXIT_INSN(),
	};
	struct test_ctx ctx = { 0 };
	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     default_map_data, sizeof(default_map_data),
					     default_license, sizeof(default_license));
	ASSERT_GE(elf_fd, 0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	ASSERT_EQ(errno, EINVAL);

	close(elf_fd);
}

TEST_F(loader, unprivileged_drop_caps)
{
	/*
	 * Drop CAP_BPF and CAP_SYS_ADMIN by either switching to an
	 * unprivileged UID or entering a new user namespace.
	 */
	if (unshare(CLONE_NEWUSER) != 0) {
		if (getuid() == 0) {
			if (setresuid(65534, 65534, 65534) != 0 &&
			    setresuid(1000, 1000, 1000) != 0)
				SKIP(return, "Unable to switch to unprivileged UID or namespace");
		} else {
			SKIP(return, "unshare(CLONE_NEWUSER) not permitted");
		}
	}

	struct test_ctx ctx = { 0 };
	int elf_fd = create_noop_loader_elf();

	ASSERT_GE(elf_fd, 0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	ASSERT_EQ(errno, EPERM);

	close(elf_fd);
}

TEST_F(loader, cap_bpf_without_perfmon)
{
	struct __user_cap_header_struct hdr = {
		.version = _LINUX_CAPABILITY_VERSION_3,
		.pid = 0,
	};
	struct __user_cap_data_struct data[2] = { 0 };

	if (syscall(__NR_capget, &hdr, data) != 0)
		SKIP(return, "capget failed");

	uint32_t bpf_bit = 1U << (CAP_BPF - 32);

	if (!(data[1].permitted & bpf_bit))
		SKIP(return, "CAP_BPF not in permitted set");

	/* Keep only CAP_BPF (drop CAP_PERFMON and CAP_SYS_ADMIN). */
	memset(data, 0, sizeof(data));
	data[1].effective = bpf_bit;
	data[1].permitted = bpf_bit;
	if (syscall(__NR_capset, &hdr, data) != 0)
		SKIP(return, "capset failed");

	struct test_ctx ctx = { 0 };
	int elf_fd = create_noop_loader_elf();

	ASSERT_GE(elf_fd, 0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(ctx),
		.prog_retval = -123,
		.ctx = (uintptr_t)&ctx,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	ASSERT_EQ(errno, EPERM);
	ASSERT_EQ(arg.prog_retval, 0);

	close(elf_fd);
}

TEST_F(loader, ctx_smaller_than_max_ctx_offset)
{
	/*
	 * Access a 4-byte field at offset 24 (max_ctx_offset = 28), while
	 * passing a 24-byte context buffer.
	 */
	struct bpf_insn insns[] = {
		BPF_LDX_MEM(BPF_W, BPF_REG_0, BPF_REG_1, sizeof(struct bpf_loader_ctx)),
		BPF_MOV64_IMM(BPF_REG_0, 0),
		BPF_EXIT_INSN(),
	};
	struct bpf_loader_ctx hdr = { 0 };
	int elf_fd = create_valid_loader_elf(insns, sizeof(insns),
					     default_map_data, sizeof(default_map_data),
					     default_license, sizeof(default_license));
	ASSERT_GE(elf_fd, 0);

	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(hdr),
		.prog_retval = -123,
		.ctx = (uintptr_t)&hdr,
	};

	errno = 0;
	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	ASSERT_EQ(errno, EINVAL);
	ASSERT_EQ(arg.prog_retval, 0);

	close(elf_fd);
}

static void *wait_on_pipe_thread(void *arg)
{
	int read_fd = *(int *)arg;
	char buf;

	while (read(read_fd, &buf, 1) < 0 && errno == EINTR)
		;
	return NULL;
}

TEST_F(loader, shared_files_ebusy)
{
	int elf_fd = create_noop_loader_elf();

	ASSERT_GE(elf_fd, 0);

	int pipefd[2];

	ASSERT_EQ(pipe(pipefd), 0);

	pthread_t tid;

	ASSERT_EQ(pthread_create(&tid, NULL, wait_on_pipe_thread, &pipefd[0]), 0);

	/* With a sibling thread sharing current->files, IOCTL must fail with EBUSY */
	struct test_ctx ctx = { 0 };
	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.ctx_size = sizeof(ctx),
		.ctx = (uintptr_t)&ctx,
	};

	errno = 0;
	EXPECT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), -1);
	EXPECT_EQ(errno, EBUSY);

	/* After unshare(CLONE_FILES), the same thread has an unshared FD table and succeeds */
	int unshare_ret = unshare(CLONE_FILES);

	EXPECT_EQ(unshare_ret, 0);
	if (unshare_ret == 0) {
		errno = 0;
		EXPECT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), 0);
		EXPECT_EQ(arg.prog_retval, 0);
	}

	char done = 1;

	EXPECT_EQ(write(pipefd[1], &done, 1), 1);
	EXPECT_EQ(pthread_join(tid, NULL), 0);

	close(pipefd[0]);
	close(pipefd[1]);
	close(elf_fd);
}

TEST_F(loader, real_light_skeleton)
{
	size_t ctx_size = offsetof(struct test_loader_lskel, links);
	int elf_fd = create_valid_loader_elf(test_loader_opts_insn, test_loader_opts_insn_sz,
					     test_loader_opts_data, test_loader_opts_data_sz,
					     "GPL", 4);
	ASSERT_GE(elf_fd, 0);

	/* Default mode (flags == 0): uninitialized skel buffer is zeroed by the kernel */
	struct test_loader_lskel skel;

	memset(&skel, 0xaa, sizeof(skel));
	struct android_bpf_fd_loader_arg arg = {
		.loader_fd = elf_fd,
		.flags = 0,
		.ctx_size = ctx_size,
		.ctx = (uintptr_t)&skel.ctx,
	};

	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &arg), 0);
	EXPECT_EQ(arg.prog_retval, 0);
	EXPECT_EQ(skel.ctx.sz, 0U);
	EXPECT_EQ(skel.ctx.flags, 0U);
	EXPECT_TRUE(skel.maps.test_map.map_fd > 0);
	EXPECT_TRUE(skel.progs.probe.prog_fd > 0);

	/* Verify map metadata */
	struct bpf_map_info minfo = { 0 };
	union bpf_attr attr = { 0 };

	attr.info.bpf_fd = skel.maps.test_map.map_fd;
	attr.info.info_len = sizeof(minfo);
	attr.info.info = (uintptr_t)&minfo;
	EXPECT_EQ(syscall(__NR_bpf, BPF_OBJ_GET_INFO_BY_FD, &attr, sizeof(attr)), 0);
	EXPECT_EQ(minfo.type, BPF_MAP_TYPE_ARRAY);
	EXPECT_EQ(minfo.key_size, 4U);
	EXPECT_EQ(minfo.value_size, 8U);
	EXPECT_EQ(minfo.max_entries, 4U);
	EXPECT_STREQ("test_map", minfo.name);

	/* Verify map operations (update and lookup) */
	uint32_t key = 0;
	uint64_t val = 0xdeadbeefcafebabeULL;
	uint64_t lookup_val = 0;

	memset(&attr, 0, sizeof(attr));
	attr.map_fd = skel.maps.test_map.map_fd;
	attr.key = (uintptr_t)&key;
	attr.value = (uintptr_t)&val;
	EXPECT_EQ(syscall(__NR_bpf, BPF_MAP_UPDATE_ELEM, &attr, sizeof(attr)), 0);

	memset(&attr, 0, sizeof(attr));
	attr.map_fd = skel.maps.test_map.map_fd;
	attr.key = (uintptr_t)&key;
	attr.value = (uintptr_t)&lookup_val;
	EXPECT_EQ(syscall(__NR_bpf, BPF_MAP_LOOKUP_ELEM, &attr, sizeof(attr)), 0);
	EXPECT_EQ(lookup_val, val);

	/* Verify prog metadata */
	struct bpf_prog_info pinfo = { 0 };

	memset(&attr, 0, sizeof(attr));
	attr.info.bpf_fd = skel.progs.probe.prog_fd;
	attr.info.info_len = sizeof(pinfo);
	attr.info.info = (uintptr_t)&pinfo;
	EXPECT_EQ(syscall(__NR_bpf, BPF_OBJ_GET_INFO_BY_FD, &attr, sizeof(attr)), 0);
	EXPECT_EQ(pinfo.type, BPF_PROG_TYPE_SOCKET_FILTER);
	EXPECT_STREQ("probe", pinfo.name);

	/* Execute probe via BPF_PROG_TEST_RUN to verify map relocation end-to-end */
	unsigned char pkt[64] = { 0 };

	memset(&attr, 0, sizeof(attr));
	attr.test.prog_fd = skel.progs.probe.prog_fd;
	attr.test.data_in = (uintptr_t)pkt;
	attr.test.data_size_in = sizeof(pkt);
	EXPECT_EQ(syscall(__NR_bpf, BPF_PROG_TEST_RUN, &attr, sizeof(attr)), 0);
	EXPECT_EQ(attr.test.retval, (uint32_t)val);

	if (skel.progs.probe.prog_fd > 0)
		close(skel.progs.probe.prog_fd);
	if (skel.maps.test_map.map_fd > 0)
		close(skel.maps.test_map.map_fd);

	/* Opt-in mode (F_LOADER_CTX): captures verifier logs */
	struct test_loader_lskel log_skel = { 0 };
	char log_buf[16384] = { 0 };

	log_skel.ctx.sz = ctx_size;
	log_skel.ctx.log_level = 1;
	log_skel.ctx.log_size = sizeof(log_buf);
	log_skel.ctx.log_buf = (uintptr_t)log_buf;

	struct android_bpf_fd_loader_arg log_arg = {
		.loader_fd = elf_fd,
		.flags = ANDROID_BPF_FD_LOADER_F_LOADER_CTX,
		.ctx_size = ctx_size,
		.ctx = (uintptr_t)&log_skel.ctx,
	};

	ASSERT_EQ(ioctl(self->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &log_arg), 0);
	EXPECT_EQ(log_arg.prog_retval, 0);
	EXPECT_GT(strlen(log_buf), 0U);
	EXPECT_TRUE(log_skel.maps.test_map.map_fd > 0);
	EXPECT_TRUE(log_skel.progs.probe.prog_fd > 0);

	if (log_skel.progs.probe.prog_fd > 0)
		close(log_skel.progs.probe.prog_fd);
	if (log_skel.maps.test_map.map_fd > 0)
		close(log_skel.maps.test_map.map_fd);
	close(elf_fd);
}

struct steal_race_state {
	int dev_fd;
	int elf_fd;
	atomic_int worker_tid;
	atomic_int stop;
	int unexpected_err;
	int succeeded;
	int ebusy_cnt;
};

static void *steal_race_worker(void *arg)
{
	struct steal_race_state *st = arg;

	if (unshare(CLONE_FILES) != 0) {
		st->unexpected_err = errno ?: -1;
		atomic_store(&st->worker_tid, -1);
		return NULL;
	}

	atomic_store(&st->worker_tid, (int)syscall(__NR_gettid));

	for (int i = 0; i < 30; i++) {
		struct test_loader_lskel skel = { 0 };
		struct android_bpf_fd_loader_arg ioctl_arg = {
			.loader_fd = st->elf_fd,
			.ctx_size = offsetof(struct test_loader_lskel, links),
			.ctx = (uintptr_t)&skel.ctx,
		};

		errno = 0;
		int ret = ioctl(st->dev_fd, ANDROID_BPF_FD_LOADER_IOCTL_RECEIVE_FD, &ioctl_arg);

		if (ret == 0) {
			st->succeeded++;
			if (skel.progs.probe.prog_fd > 0)
				close(skel.progs.probe.prog_fd);
			if (skel.maps.test_map.map_fd > 0)
				close(skel.maps.test_map.map_fd);
		} else if (errno == EBUSY) {
			st->ebusy_cnt++;
		} else {
			st->unexpected_err = errno;
			break;
		}
	}

	atomic_store(&st->stop, 1);
	return NULL;
}

static bool stolen_loader_prog_is_runnable(int fd)
{
	struct bpf_prog_info pinfo = { 0 };
	union bpf_attr attr = { 0 };

	attr.info.bpf_fd = fd;
	attr.info.info_len = sizeof(pinfo);
	attr.info.info = (uintptr_t)&pinfo;
	if (syscall(__NR_bpf, BPF_OBJ_GET_INFO_BY_FD, &attr, sizeof(attr)) != 0)
		return false;

	if (pinfo.type != BPF_PROG_TYPE_SYSCALL ||
	    strncmp(pinfo.name, "__loader.prog", sizeof(pinfo.name)) != 0)
		return false;

	struct test_loader_lskel skel = { 0 };

	skel.ctx.sz = offsetof(struct test_loader_lskel, links);
	memset(&attr, 0, sizeof(attr));
	attr.test.prog_fd = fd;
	attr.test.ctx_in = (uintptr_t)&skel.ctx;
	attr.test.ctx_size_in = skel.ctx.sz;

	int ret = syscall(__NR_bpf, BPF_PROG_TEST_RUN, &attr, sizeof(attr));

	if (skel.progs.probe.prog_fd > 0)
		close(skel.progs.probe.prog_fd);
	if (skel.maps.test_map.map_fd > 0)
		close(skel.maps.test_map.map_fd);

	return ret == 0 && (int)attr.test.retval >= 0;
}

static bool stolen_loader_map_has_data(int fd)
{
	struct bpf_map_info minfo = { 0 };
	union bpf_attr attr = { 0 };

	attr.info.bpf_fd = fd;
	attr.info.info_len = sizeof(minfo);
	attr.info.info = (uintptr_t)&minfo;
	if (syscall(__NR_bpf, BPF_OBJ_GET_INFO_BY_FD, &attr, sizeof(attr)) != 0)
		return false;

	if (minfo.type != BPF_MAP_TYPE_ARRAY ||
	    strncmp(minfo.name, "__loader.map", sizeof(minfo.name)) != 0 ||
	    minfo.value_size != test_loader_opts_data_sz)
		return false;

	unsigned char *buf = calloc(1, minfo.value_size);

	if (!buf)
		return false;

	uint32_t key = 0;

	memset(&attr, 0, sizeof(attr));
	attr.map_fd = fd;
	attr.key = (uintptr_t)&key;
	attr.value = (uintptr_t)buf;

	/*
	 * Check whether any non-zero payload byte from `test_loader_opts_data` was populated into
	 * `__loader.map`. (Ignore zeroed relocation slots such as `btf_load_attr.btf`, which a
	 * concurrent `BPF_PROG_TEST_RUN` from `stolen_loader_prog_is_runnable()` may write via
	 * `emit_rel_store` before failing its first `bpf_sys_bpf()` call with `-EINVAL`.)
	 */
	bool has_payload = false;

	if (syscall(__NR_bpf, BPF_MAP_LOOKUP_ELEM, &attr, sizeof(attr)) == 0) {
		for (uint32_t i = 0; i < minfo.value_size; i++) {
			if ((unsigned char)test_loader_opts_data[i] != 0 && buf[i] != 0) {
				has_payload = true;
				break;
			}
		}
	}

	free(buf);
	return has_payload;
}

TEST_F(loader, loader_objects_not_stealable)
{
	int elf_fd = create_valid_loader_elf(test_loader_opts_insn, test_loader_opts_insn_sz,
					     test_loader_opts_data, test_loader_opts_data_sz,
					     "GPL", 4);
	ASSERT_GE(elf_fd, 0);

	struct steal_race_state st = {
		.dev_fd = self->dev_fd,
		.elf_fd = elf_fd,
		.worker_tid = 0,
		.stop = 0,
	};

	pthread_t tid;

	ASSERT_EQ(pthread_create(&tid, NULL, steal_race_worker, &st), 0);

	int wtid = 0;

	while ((wtid = atomic_load(&st.worker_tid)) == 0)
		sched_yield();

	int pidfd = -1;

	if (wtid > 0)
		pidfd = (int)syscall(__NR_pidfd_open, wtid, PIDFD_THREAD);

	bool stolen_prog_runnable = false;
	bool stolen_map_populated = false;

	while (!atomic_load(&st.stop)) {
		if (pidfd >= 0) {
			for (int slot = elf_fd + 1; slot <= elf_fd + 6; slot++) {
				int got = (int)syscall(__NR_pidfd_getfd, pidfd, slot, 0);

				if (got >= 0) {
					if (stolen_loader_prog_is_runnable(got))
						stolen_prog_runnable = true;
					if (stolen_loader_map_has_data(got))
						stolen_map_populated = true;
					close(got);
				}
			}
		}

		uint32_t id = 0;

		for (;;) {
			union bpf_attr next_attr = { .start_id = id };

			if (syscall(__NR_bpf, BPF_PROG_GET_NEXT_ID, &next_attr,
				    sizeof(next_attr)) != 0)
				break;
			id = next_attr.next_id;

			union bpf_attr fd_attr = { .prog_id = id };
			int pfd = (int)syscall(__NR_bpf, BPF_PROG_GET_FD_BY_ID, &fd_attr,
					       sizeof(fd_attr));
			if (pfd >= 0) {
				if (stolen_loader_prog_is_runnable(pfd))
					stolen_prog_runnable = true;
				close(pfd);
			}
		}

		id = 0;
		for (;;) {
			union bpf_attr next_attr = { .start_id = id };

			if (syscall(__NR_bpf, BPF_MAP_GET_NEXT_ID, &next_attr,
				    sizeof(next_attr)) != 0)
				break;
			id = next_attr.next_id;

			union bpf_attr fd_attr = { .map_id = id };
			int mfd = (int)syscall(__NR_bpf, BPF_MAP_GET_FD_BY_ID, &fd_attr,
					       sizeof(fd_attr));
			if (mfd >= 0) {
				if (stolen_loader_map_has_data(mfd))
					stolen_map_populated = true;
				close(mfd);
			}
		}
	}

	EXPECT_EQ(pthread_join(tid, NULL), 0);
	if (pidfd >= 0)
		close(pidfd);

	EXPECT_EQ(st.unexpected_err, 0);
	EXPECT_FALSE(stolen_prog_runnable);
	EXPECT_FALSE(stolen_map_populated);
	EXPECT_GT(st.succeeded + st.ebusy_cnt, 0);

	close(elf_fd);
}

TEST_HARNESS_MAIN
