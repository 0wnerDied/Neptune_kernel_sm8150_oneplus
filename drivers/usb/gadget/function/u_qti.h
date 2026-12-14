/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _U_QTI_H_
#define _U_QTI_H_

struct f_qti;

#if IS_ENABLED(CONFIG_USB_CONFIGFS_RNDIS_GSI) && IS_REACHABLE(CONFIG_QCOM_IPA)
int qti_register(struct f_qti **result, const char *name);
void qti_unregister(struct f_qti *qti);
struct usb_function *qti_alloc(struct f_qti *qti);
#else
static inline int qti_register(struct f_qti **result, const char *name)
{
	return -EINVAL;
}

static inline void qti_unregister(struct f_qti *qti)
{
}

static inline struct usb_function *qti_alloc(struct f_qti *qti)
{
	return ERR_PTR(-ENODEV);
}
#endif

#endif
