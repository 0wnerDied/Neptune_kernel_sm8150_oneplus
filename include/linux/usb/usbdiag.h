/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_USB_USBDIAG_H
#define _LINUX_USB_USBDIAG_H

#include <linux/types.h>

/* The largest AP mask request has an eight-byte header and 200 words. */
#define DIAG_USB_CMD_SIZE	1024

bool qcom_diag_available(void);
void qcom_diag_reset(void);
size_t qcom_diag_command(u64 session, u8 *packet, size_t len);
u64 usb_diag_session(void);
int usb_diag_write(u64 session, const u8 *data, size_t len);

#endif
