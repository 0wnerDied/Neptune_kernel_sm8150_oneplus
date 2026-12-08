/*
 * Copyright (c) 2012-2019 The Linux Foundation. All rights reserved.
 *
 * Permission to use, copy, modify, and/or distribute this software for
 * any purpose with or without fee is hereby granted, provided that the
 * above copyright notice and this permission notice appear in all
 * copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL
 * WARRANTIES WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE
 * AUTHOR BE LIABLE FOR ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL
 * DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR
 * PROFITS, WHETHER IN AN ACTION OF CONTRACT, NEGLIGENCE OR OTHER
 * TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR
 * PERFORMANCE OF THIS SOFTWARE.
 */

#ifndef REMOVE_PKT_LOG
#ifndef EXPORT_SYMTAB
#define EXPORT_SYMTAB
#endif
#ifndef __KERNEL__
#define __KERNEL__
#endif
/*
 * Linux specific implementation of Pktlogs for 802.11ac
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/vmalloc.h>
#include <linux/proc_fs.h>
#include <linux/sysctl.h>
#include <pktlog_ac_i.h>
#include <pktlog_ac_fmt.h>
#include "i_host_diag_core_log.h"
#include "host_diag_core_log.h"
#include "ani_global.h"

#define PKTLOG_DEVNAME_SIZE     32
#define MAX_WLANDEV             1

#ifdef MULTI_IF_NAME
#define PKTLOG_PROC_DIR         "ath_pktlog" MULTI_IF_NAME
#else
#define PKTLOG_PROC_DIR         "ath_pktlog"
#endif

/* Permissions for creating proc entries */
#define PKTLOG_PROC_PERM        0444
#define PKTLOG_PROCSYS_PERM     0644

static struct proc_dir_entry *g_pktlog_pde;

static DEFINE_MUTEX(proc_mutex);

static int pktlog_attach(struct hif_opaque_softc *scn);
static void pktlog_detach(struct hif_opaque_softc *scn);
static int pktlog_open(struct inode *i, struct file *f);
static int pktlog_release(struct inode *i, struct file *f);
static ssize_t pktlog_read(struct file *file, char __user *buf, size_t nbytes,
			   loff_t *ppos);

static const struct proc_ops pktlog_proc_ops = {
	.proc_open = pktlog_open,
	.proc_release = pktlog_release,
	.proc_read = pktlog_read,
	.proc_lseek = default_llseek,
};

void pktlog_disable_adapter_logging(struct hif_opaque_softc *scn)
{
	struct pktlog_dev_t *pl_dev = get_pktlog_handle();
	if (pl_dev)
		pl_dev->pl_info->log_state = 0;
}

int pktlog_alloc_buf(struct hif_opaque_softc *scn)
{
	uint32_t page_cnt;
	unsigned long vaddr;
	struct page *vpg;
	struct pktlog_dev_t *pl_dev;
	struct ath_pktlog_info *pl_info;
	struct ath_pktlog_buf *buffer;

	pl_dev = get_pktlog_handle();

	if (!pl_dev) {
		qdf_nofl_info(PKTLOG_TAG
			      "%s: pdev_txrx_handle->pl_dev is null", __func__);
		return -EINVAL;
	}

	pl_info = pl_dev->pl_info;

	page_cnt = (sizeof(*(pl_info->buf)) + pl_info->buf_size) / PAGE_SIZE;

	qdf_spin_lock_bh(&pl_info->log_lock);
	if (pl_info->buf) {
		qdf_spin_unlock_bh(&pl_info->log_lock);
		qdf_nofl_info(PKTLOG_TAG "Buffer is already in use");
		return -EINVAL;
	}
	qdf_spin_unlock_bh(&pl_info->log_lock);

	buffer = vmalloc((page_cnt + 2) * PAGE_SIZE);
	if (!buffer) {
		return -ENOMEM;
	}

	buffer = (struct ath_pktlog_buf *)
		       (((unsigned long)(buffer) + PAGE_SIZE - 1)
			& PAGE_MASK);

	for (vaddr = (unsigned long)(buffer);
	     vaddr < ((unsigned long)(buffer) + (page_cnt * PAGE_SIZE));
	     vaddr += PAGE_SIZE) {
		vpg = vmalloc_to_page((const void *)vaddr);
		SetPageReserved(vpg);
	}

	qdf_spin_lock_bh(&pl_info->log_lock);
	if (pl_info->buf)
		pktlog_release_buf(scn);

	pl_info->buf =  buffer;
	qdf_spin_unlock_bh(&pl_info->log_lock);
	return 0;
}

void pktlog_release_buf(struct hif_opaque_softc *scn)
{
	unsigned long page_cnt;
	unsigned long vaddr;
	struct page *vpg;
	struct pktlog_dev_t *pl_dev;
	struct ath_pktlog_info *pl_info;

	pl_dev = get_pktlog_handle();

	if (!pl_dev) {
		qdf_print("%s: invalid pl_dev handle", __func__);
		return;
	}

	if (!pl_dev->pl_info) {
		qdf_print("%s: invalid pl_dev handle", __func__);
		return;
	}

	pl_info = pl_dev->pl_info;

	page_cnt = ((sizeof(*(pl_info->buf)) + pl_info->buf_size) /
		    PAGE_SIZE) + 1;

	for (vaddr = (unsigned long)(pl_info->buf);
	     vaddr < (unsigned long)(pl_info->buf) + (page_cnt * PAGE_SIZE);
	     vaddr += PAGE_SIZE) {
		vpg = vmalloc_to_page((const void *)vaddr);
		ClearPageReserved(vpg);
	}

	vfree(pl_info->buf);
	pl_info->buf = NULL;
}

static void pktlog_cleanup(struct ath_pktlog_info *pl_info)
{
	pl_info->log_state = 0;
	PKTLOG_LOCK_DESTROY(pl_info);
	mutex_destroy(&pl_info->pktlog_mutex);
}

static int ath_sysctl_pktlog_enable(const struct ctl_table *ctl, int write,
				    void *buffer, size_t *lenp, loff_t *ppos)
{
	struct hif_opaque_softc *scn = ctl->extra1;
	int enable, ret;
	const struct ctl_table table = {
		.procname = ctl->procname,
		.data = &enable,
		.maxlen = sizeof(enable),
	};
	struct pktlog_dev_t *pl_dev;

	if (!scn)
		return -EINVAL;

	guard(mutex)(&proc_mutex);
	pl_dev = get_pktlog_handle();
	if (!pl_dev || !pl_dev->pl_info)
		return -ENODEV;

	enable = READ_ONCE(pl_dev->pl_info->log_state);

	ret = proc_dointvec(&table, write, buffer, lenp, ppos);
	if (!ret && write && *lenp)
		ret = pl_dev->pl_funcs->pktlog_enable(scn, enable,
						     cds_is_packet_log_enabled(),
						     0, 1);

	return ret;
}

static int ath_sysctl_pktlog_size(const struct ctl_table *ctl, int write,
				  void *buffer, size_t *lenp, loff_t *ppos)
{
	struct hif_opaque_softc *scn = ctl->extra1;
	int size, ret;
	const struct ctl_table table = {
		.procname = ctl->procname,
		.data = &size,
		.maxlen = sizeof(size),
	};
	struct pktlog_dev_t *pl_dev;

	if (!scn)
		return -EINVAL;

	guard(mutex)(&proc_mutex);
	pl_dev = get_pktlog_handle();
	if (!pl_dev || !pl_dev->pl_info)
		return -ENODEV;

	size = READ_ONCE(pl_dev->pl_info->buf_size);

	ret = proc_dointvec(&table, write, buffer, lenp, ppos);
	if (!ret && write && *lenp)
		ret = pl_dev->pl_funcs->pktlog_setsize(scn, size);

	return ret;
}

static int pktlog_sysctl_register(struct ath_pktlog_info_lnx *pl_info_lnx,
				  struct hif_opaque_softc *scn,
				  const char *proc_name)
{
	struct ath_pktlog_info *info = &pl_info_lnx->info;
	const struct ctl_table entries[] = {
		{
			.procname = "enable",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = ath_sysctl_pktlog_enable,
			.extra1 = scn,
		}, {
			.procname = "size",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = ath_sysctl_pktlog_size,
			.extra1 = scn,
		}, {
			.procname = "options",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->options,
			.maxlen = sizeof(info->options),
		}, {
			.procname = "sack_thr",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->sack_thr,
			.maxlen = sizeof(info->sack_thr),
		}, {
			.procname = "tail_length",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->tail_length,
			.maxlen = sizeof(info->tail_length),
		}, {
			.procname = "thruput_thresh",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->thruput_thresh,
			.maxlen = sizeof(info->thruput_thresh),
		}, {
			.procname = "phyerr_thresh",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->phyerr_thresh,
			.maxlen = sizeof(info->phyerr_thresh),
		}, {
			.procname = "per_thresh",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->per_thresh,
			.maxlen = sizeof(info->per_thresh),
		}, {
			.procname = "trigger_interval",
			.mode = PKTLOG_PROCSYS_PERM,
			.proc_handler = proc_dointvec,
			.data = &info->trigger_interval,
			.maxlen = sizeof(info->trigger_interval),
		},
	};
	char path[sizeof(PKTLOG_PROC_DIR) + PKTLOG_DEVNAME_SIZE];

	static_assert(sizeof(entries) == sizeof(pl_info_lnx->sysctls));
	memcpy(pl_info_lnx->sysctls, entries, sizeof(entries));

	if (snprintf(path, sizeof(path), "%s/%s", PKTLOG_PROC_DIR,
		     proc_name) >= sizeof(path))
		return -ENAMETOOLONG;

	pl_info_lnx->sysctl_header = register_sysctl(path, pl_info_lnx->sysctls);
	if (!pl_info_lnx->sysctl_header)
		return -EINVAL;

	return 0;
}

static int pktlog_attach(struct hif_opaque_softc *scn)
{
	struct pktlog_dev_t *pl_dev = get_pktlog_handle();
	struct ath_pktlog_info_lnx *pl_info_lnx;
	struct ath_pktlog_info *info;
	struct proc_dir_entry *entry;
	int ret = -EINVAL;

	if (!pl_dev)
		return -EINVAL;

	pl_info_lnx = kzalloc_obj(*pl_info_lnx);
	if (!pl_info_lnx)
		return -ENOMEM;

	info = &pl_info_lnx->info;
	pl_dev->pl_info = info;
	pl_dev->name = WLANDEV_BASENAME;

	if (!pl_dev->pl_funcs)
		pl_dev->pl_funcs = &ol_pl_funcs;

	pl_dev->pl_funcs->pktlog_init(scn);

	/* Publish the proc entry and its sysctl state together to openers. */
	mutex_lock(&info->pktlog_mutex);
	entry = proc_create_data(pl_dev->name, PKTLOG_PROC_PERM, g_pktlog_pde,
				 &pktlog_proc_ops, info);
	pl_info_lnx->proc_entry = entry;
	if (entry)
		ret = pktlog_sysctl_register(pl_info_lnx, scn, pl_dev->name);
	mutex_unlock(&info->pktlog_mutex);

	if (!ret)
		return 0;

	proc_remove(entry);
	pktlog_cleanup(info);
	pl_dev->pl_info = NULL;
	kfree(pl_info_lnx);

	return ret;
}

static void pktlog_detach(struct hif_opaque_softc *scn)
{
	struct ath_pktlog_info_lnx *pl_info_lnx;
	struct ctl_table_header *sysctl_header;
	struct ath_pktlog_info *pl_info;
	struct pktlog_dev_t *pl_dev = get_pktlog_handle();

	if (!pl_dev) {
		qdf_nofl_info("%s: Invalid pktlog context", __func__);
		ASSERT(0);
		return;
	}

	pl_info = pl_dev->pl_info;
	if (!pl_info) {
		qdf_print("%s: Invalid pktlog handle", __func__);
		ASSERT(0);
		return;
	}
	pl_info_lnx = PL_INFO_LNX(pl_info);
	mutex_lock(&pl_info->pktlog_mutex);
	sysctl_header = pl_info_lnx->sysctl_header;
	pl_info_lnx->sysctl_header = NULL;
	mutex_unlock(&pl_info->pktlog_mutex);

	/* Proc teardown may call pktlog_release() and take pktlog_mutex. */
	unregister_sysctl_table(sysctl_header);
	proc_remove(pl_info_lnx->proc_entry);

	qdf_spin_lock_bh(&pl_info->log_lock);

	if (pl_info->buf) {
		pktlog_release_buf(scn);
		pl_dev->tgt_pktlog_alloced = false;
	}
	qdf_spin_unlock_bh(&pl_info->log_lock);
	pktlog_cleanup(pl_info);

	pl_dev->pl_info = NULL;
	kfree(pl_info_lnx);
}

static int __pktlog_open(struct inode *i, struct file *f)
{
	struct hif_opaque_softc *scn;
	struct pktlog_dev_t *pl_dev;
	struct ath_pktlog_info *pl_info;
	struct ath_pktlog_info_lnx *pl_info_lnx;
	int ret = 0;

	scn = cds_get_context(QDF_MODULE_ID_HIF);
	if (!scn) {
		qdf_print("%s: Invalid scn context", __func__);
		ASSERT(0);
		return -EINVAL;
	}

	pl_dev = get_pktlog_handle();

	if (!pl_dev) {
		qdf_print("%s: Invalid pktlog handle", __func__);
		ASSERT(0);
		return -ENODEV;
	}

	pl_info = pl_dev->pl_info;

	if (!pl_info) {
		qdf_nofl_err("%s: pl_info NULL", __func__);
		return -EINVAL;
	}

	mutex_lock(&pl_info->pktlog_mutex);
	pl_info_lnx = PL_INFO_LNX(pl_info);

	if (!pl_info_lnx->sysctl_header) {
		mutex_unlock(&pl_info->pktlog_mutex);
		return -ENODEV;
	}

	if (pl_info->curr_pkt_state != PKTLOG_OPR_NOT_IN_PROGRESS) {
		mutex_unlock(&pl_info->pktlog_mutex);
		qdf_print("%s: plinfo state (%d) != PKTLOG_OPR_NOT_IN_PROGRESS",
			  __func__, pl_info->curr_pkt_state);
		return -EBUSY;
	}

	pl_info->curr_pkt_state = PKTLOG_OPR_IN_PROGRESS_READ_START;

	pl_info->init_saved_state = pl_info->log_state;
	if (!pl_info->log_state) {
		/* Pktlog is already disabled.
		 * Proceed to read directly.
		 */
		pl_info->curr_pkt_state =
			PKTLOG_OPR_IN_PROGRESS_READ_START_PKTLOG_DISABLED;
		mutex_unlock(&pl_info->pktlog_mutex);
		return ret;
	}
	/* Disbable the pktlog internally. */
	ret = pl_dev->pl_funcs->pktlog_disable(scn);
	pl_info->log_state = 0;
	pl_info->curr_pkt_state =
			PKTLOG_OPR_IN_PROGRESS_READ_START_PKTLOG_DISABLED;
	mutex_unlock(&pl_info->pktlog_mutex);
	return ret;
}

static int pktlog_open(struct inode *i, struct file *f)
{
	struct qdf_op_sync *op_sync;
	int errno;

	errno = qdf_op_protect(&op_sync);
	if (errno)
		return errno;

	errno = __pktlog_open(i, f);

	qdf_op_unprotect(op_sync);

	return errno;
}

static int __pktlog_release(struct inode *i, struct file *f)
{
	struct hif_opaque_softc *scn;
	struct pktlog_dev_t *pl_dev;
	struct ath_pktlog_info *pl_info;
	struct ath_pktlog_info_lnx *pl_info_lnx;
	int ret = 0;

	scn = cds_get_context(QDF_MODULE_ID_HIF);
	if (!scn) {
		qdf_print("%s: Invalid scn context", __func__);
		ASSERT(0);
		return -EINVAL;
	}

	pl_dev = get_pktlog_handle();

	if (!pl_dev) {
		qdf_print("%s: Invalid pktlog handle", __func__);
		ASSERT(0);
		return -ENODEV;
	}

	pl_info = pl_dev->pl_info;

	if (!pl_info) {
		qdf_print("%s: Invalid pktlog info", __func__);
		ASSERT(0);
		return -EINVAL;
	}

	mutex_lock(&pl_info->pktlog_mutex);
	pl_info_lnx = PL_INFO_LNX(pl_info);

	if (!pl_info_lnx->sysctl_header) {
		pl_info->curr_pkt_state = PKTLOG_OPR_NOT_IN_PROGRESS;
		mutex_unlock(&pl_info->pktlog_mutex);
		return -ENODEV;
	}
	pl_info->curr_pkt_state = PKTLOG_OPR_IN_PROGRESS_READ_COMPLETE;
	/*clear pktlog buffer.*/
	pktlog_clearbuff(scn, true);
	pl_info->log_state = pl_info->init_saved_state;
	pl_info->init_saved_state = 0;

	/*Enable pktlog again*/
	ret = __pktlog_enable(
			(struct hif_opaque_softc *)scn, pl_info->log_state,
			cds_is_packet_log_enabled(), 0, 1);

	pl_info->curr_pkt_state = PKTLOG_OPR_NOT_IN_PROGRESS;
	mutex_unlock(&pl_info->pktlog_mutex);
	if (ret != 0)
		qdf_print("%s: pktlog cannot be enabled. ret value %d",
			  __func__, ret);

	return ret;
}

static int pktlog_release(struct inode *i, struct file *f)
{
	struct qdf_op_sync *op_sync;
	int errno;

	errno = qdf_op_protect(&op_sync);
	if (errno)
		return errno;

	errno = __pktlog_release(i, f);

	qdf_op_unprotect(op_sync);

	return errno;
}

#ifndef MIN
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif

/**
 * pktlog_read_proc_entry() - This function is used to read data from the
 * proc entry into the readers buffer
 * @buf:     Readers buffer
 * @nbytes:  Number of bytes to read
 * @ppos:    Offset within the drivers buffer
 * @pl_info: Packet log information pointer
 * @read_complete: Boolean value indication whether read is complete
 *
 * This function is used to read data from the proc entry into the readers
 * buffer. Its functionality is similar to 'pktlog_read' which does
 * copy to user to the user space buffer
 *
 * Return: Number of bytes read from the buffer
 *
 */
	ssize_t
pktlog_read_proc_entry(char *buf, size_t nbytes, loff_t *ppos,
		struct ath_pktlog_info *pl_info, bool *read_complete)
{
	size_t bufhdr_size;
	size_t count = 0, ret_val = 0;
	int rem_len;
	int start_offset, end_offset;
	int fold_offset, ppos_data, cur_rd_offset, cur_wr_offset;
	struct ath_pktlog_buf *log_buf;

	qdf_spin_lock_bh(&pl_info->log_lock);
	log_buf = pl_info->buf;

	*read_complete = false;

	if (!log_buf) {
		*read_complete = true;
		qdf_spin_unlock_bh(&pl_info->log_lock);
		return 0;
	}

	if (*ppos == 0 && pl_info->log_state) {
		pl_info->saved_state = pl_info->log_state;
		pl_info->log_state = 0;
	}

	bufhdr_size = sizeof(log_buf->bufhdr);

	/* copy valid log entries from circular buffer into user space */
	rem_len = nbytes;
	count = 0;

	if (*ppos < bufhdr_size) {
		count = MIN((bufhdr_size - *ppos), rem_len);
		qdf_mem_copy(buf, ((char *)&log_buf->bufhdr) + *ppos,
				count);
		rem_len -= count;
		ret_val += count;
	}

	start_offset = log_buf->rd_offset;
	cur_wr_offset = log_buf->wr_offset;

	if ((rem_len == 0) || (start_offset < 0))
		goto rd_done;

	fold_offset = -1;
	cur_rd_offset = start_offset;

	/* Find the last offset and fold-offset if the buffer is folded */
	do {
		struct ath_pktlog_hdr *log_hdr;
		int log_data_offset;

		log_hdr = (struct ath_pktlog_hdr *) (log_buf->log_data +
				cur_rd_offset);

		log_data_offset = cur_rd_offset + sizeof(struct ath_pktlog_hdr);

		if ((fold_offset == -1)
				&& ((pl_info->buf_size - log_data_offset)
					<= log_hdr->size))
			fold_offset = log_data_offset - 1;

		PKTLOG_MOV_RD_IDX(cur_rd_offset, log_buf, pl_info->buf_size);

		if ((fold_offset == -1) && (cur_rd_offset == 0)
				&& (cur_rd_offset != cur_wr_offset))
			fold_offset = log_data_offset + log_hdr->size - 1;

		end_offset = log_data_offset + log_hdr->size - 1;
	} while (cur_rd_offset != cur_wr_offset);

	ppos_data = *ppos + ret_val - bufhdr_size + start_offset;

	if (fold_offset == -1) {
		if (ppos_data > end_offset)
			goto rd_done;

		count = MIN(rem_len, (end_offset - ppos_data + 1));
		qdf_mem_copy(buf + ret_val,
				log_buf->log_data + ppos_data,
				count);
		ret_val += count;
		rem_len -= count;
	} else {
		if (ppos_data <= fold_offset) {
			count = MIN(rem_len, (fold_offset - ppos_data + 1));
			qdf_mem_copy(buf + ret_val,
					log_buf->log_data + ppos_data,
					count);
			ret_val += count;
			rem_len -= count;
		}

		if (rem_len == 0)
			goto rd_done;

		ppos_data =
			*ppos + ret_val - (bufhdr_size +
					(fold_offset - start_offset + 1));

		if (ppos_data <= end_offset) {
			count = MIN(rem_len, (end_offset - ppos_data + 1));
			qdf_mem_copy(buf + ret_val,
					log_buf->log_data + ppos_data,
					count);
			ret_val += count;
			rem_len -= count;
		}
	}

rd_done:
	if ((ret_val < nbytes) && pl_info->saved_state) {
		pl_info->log_state = pl_info->saved_state;
		pl_info->saved_state = 0;
	}
	*ppos += ret_val;

	if (ret_val == 0) {
		/* Write pointer might have been updated during the read.
		 * So, if some data is written into, lets not reset the pointers
		 * We can continue to read from the offset position
		 */
		if (cur_wr_offset != log_buf->wr_offset) {
			*read_complete = false;
		} else {
			pl_info->buf->rd_offset = -1;
			pl_info->buf->wr_offset = 0;
			pl_info->buf->bytes_written = 0;
			pl_info->buf->offset = PKTLOG_READ_OFFSET;
			*read_complete = true;
		}
	}
	qdf_spin_unlock_bh(&pl_info->log_lock);
	return ret_val;
}

static ssize_t
__pktlog_read(struct ath_pktlog_info *pl_info, char __user *buf,
	      size_t nbytes, loff_t *ppos)
{
	size_t bufhdr_size;
	size_t count = 0, ret_val = 0;
	int rem_len;
	int start_offset, end_offset;
	int fold_offset, ppos_data, cur_rd_offset;
	struct ath_pktlog_buf *log_buf;

	qdf_spin_lock_bh(&pl_info->log_lock);
	log_buf = pl_info->buf;

	if (!log_buf) {
		qdf_spin_unlock_bh(&pl_info->log_lock);
		return 0;
	}

	if (pl_info->log_state) {
		/* Read is not allowed when write is going on
		 * When issuing cat command, ensure to send
		 * pktlog disable command first.
		 */
		qdf_spin_unlock_bh(&pl_info->log_lock);
		return -EINVAL;
	}

	if (*ppos == 0 && pl_info->log_state) {
		pl_info->saved_state = pl_info->log_state;
		pl_info->log_state = 0;
	}

	bufhdr_size = sizeof(log_buf->bufhdr);

	/* copy valid log entries from circular buffer into user space */

	rem_len = nbytes;
	count = 0;

	if (*ppos < bufhdr_size) {
		count = QDF_MIN((bufhdr_size - *ppos), rem_len);
		qdf_spin_unlock_bh(&pl_info->log_lock);
		if (copy_to_user(buf, ((char *)&log_buf->bufhdr) + *ppos,
				 count)) {
			return -EFAULT;
		}
		rem_len -= count;
		ret_val += count;
		qdf_spin_lock_bh(&pl_info->log_lock);
	}

	start_offset = log_buf->rd_offset;

	if ((rem_len == 0) || (start_offset < 0))
		goto rd_done;

	fold_offset = -1;
	cur_rd_offset = start_offset;

	/* Find the last offset and fold-offset if the buffer is folded */
	do {
		struct ath_pktlog_hdr *log_hdr;
		int log_data_offset;

		log_hdr = (struct ath_pktlog_hdr *)(log_buf->log_data +
						    cur_rd_offset);

		log_data_offset = cur_rd_offset + sizeof(struct ath_pktlog_hdr);

		if ((fold_offset == -1)
		    && ((pl_info->buf_size - log_data_offset)
			<= log_hdr->size))
			fold_offset = log_data_offset - 1;

		PKTLOG_MOV_RD_IDX(cur_rd_offset, log_buf, pl_info->buf_size);

		if ((fold_offset == -1) && (cur_rd_offset == 0)
		    && (cur_rd_offset != log_buf->wr_offset))
			fold_offset = log_data_offset + log_hdr->size - 1;

		end_offset = log_data_offset + log_hdr->size - 1;
	} while (cur_rd_offset != log_buf->wr_offset);

	ppos_data = *ppos + ret_val - bufhdr_size + start_offset;

	if (fold_offset == -1) {
		if (ppos_data > end_offset)
			goto rd_done;

		count = QDF_MIN(rem_len, (end_offset - ppos_data + 1));
		qdf_spin_unlock_bh(&pl_info->log_lock);

		if (copy_to_user(buf + ret_val,
				 log_buf->log_data + ppos_data, count)) {
			return -EFAULT;
		}

		ret_val += count;
		rem_len -= count;
		qdf_spin_lock_bh(&pl_info->log_lock);
	} else {
		if (ppos_data <= fold_offset) {
			count = QDF_MIN(rem_len, (fold_offset - ppos_data + 1));
			qdf_spin_unlock_bh(&pl_info->log_lock);
			if (copy_to_user(buf + ret_val,
					 log_buf->log_data + ppos_data,
					 count)) {
				return -EFAULT;
			}
			ret_val += count;
			rem_len -= count;
			qdf_spin_lock_bh(&pl_info->log_lock);
		}

		if (rem_len == 0)
			goto rd_done;

		ppos_data =
			*ppos + ret_val - (bufhdr_size +
					   (fold_offset - start_offset + 1));

		if (ppos_data <= end_offset) {
			count = QDF_MIN(rem_len, (end_offset - ppos_data + 1));
			qdf_spin_unlock_bh(&pl_info->log_lock);
			if (copy_to_user(buf + ret_val,
					 log_buf->log_data + ppos_data,
					 count)) {
				return -EFAULT;
			}
			ret_val += count;
			rem_len -= count;
			qdf_spin_lock_bh(&pl_info->log_lock);
		}
	}

rd_done:
	if ((ret_val < nbytes) && pl_info->saved_state) {
		pl_info->log_state = pl_info->saved_state;
		pl_info->saved_state = 0;
	}
	*ppos += ret_val;

	qdf_spin_unlock_bh(&pl_info->log_lock);
	return ret_val;
}

static ssize_t
pktlog_read(struct file *file, char __user *buf, size_t nbytes, loff_t *ppos)
{
	struct ath_pktlog_info *info = pde_data(file_inode(file));
	struct qdf_op_sync *op_sync;
	ssize_t err_size;

	if (!info)
		return 0;

	err_size = qdf_op_protect(&op_sync);
	if (err_size)
		return err_size;

	mutex_lock(&info->pktlog_mutex);
	err_size = __pktlog_read(info, buf, nbytes, ppos);
	mutex_unlock(&info->pktlog_mutex);

	qdf_op_unprotect(op_sync);

	return err_size;
}

int pktlogmod_init(void *context)
{
	int ret;

	/* create the proc directory entry */
	g_pktlog_pde = proc_mkdir(PKTLOG_PROC_DIR, NULL);

	if (!g_pktlog_pde) {
		qdf_nofl_info(PKTLOG_TAG "%s: proc_mkdir failed", __func__);
		return -EPERM;
	}

	/* Attach packet log */
	ret = pktlog_attach((struct hif_opaque_softc *)context);

	/* If packet log init failed */
	if (ret)
		goto attach_fail;

	return ret;

attach_fail:
	proc_remove(g_pktlog_pde);
	g_pktlog_pde = NULL;

	return ret;
}

void pktlogmod_exit(void *context)
{
	if (!g_pktlog_pde)
		return;

	pktlog_detach((struct hif_opaque_softc *)context);

	proc_remove(g_pktlog_pde);
	g_pktlog_pde = NULL;
}
#endif
