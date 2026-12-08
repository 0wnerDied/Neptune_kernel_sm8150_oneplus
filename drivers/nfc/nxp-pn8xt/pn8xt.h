/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _NFC_NXP_PN8XT_H
#define _NFC_NXP_PN8XT_H

#include <linux/ioctl.h>
#include <linux/types.h>

struct device;
struct gpio_desc;
struct pn8xt_nfc;
struct pn8xt_power;
struct spi_driver;

enum pn553_power_request {
	PN553_POWER_OFF,
	PN553_POWER_ON,
	PN553_DOWNLOAD_RESET,
	PN553_ISO_RESET,
	PN553_DOWNLOAD_ENABLE,
};

/* /dev/pn553 takes a scalar, except for the status output pointer. */
#define PN8XT_SET_PWR _IOW(0xe9, 0x01, __u32)
#define PN8XT_SET_SPI_PWR _IOW(0xe9, 0x02, __u32)
#define PN8XT_GET_PWR_STATUS _IOR(0xe9, 0x03, __u32)
#define PN8XT_SET_WIRED_ACCESS _IOW(0xe9, 0x04, __u32)
#define PN8XT_SET_NFC_SERVICE_PID _IOW(0xe9, 0x05, __u32)
#define PN8XT_GET_ESE_ACCESS _IOW(0xe9, 0x06, __u32)
#define PN8XT_SET_POWER_SCM _IOW(0xe9, 0x07, __u32)
#define PN8XT_REL_SVDD_WAIT _IOW(0xe9, 0x08, __u32)
#define PN8XT_SET_DN_STATUS _IOW(0xe9, 0x09, __u32)
#define PN8XT_REL_DWP_WAIT _IOW(0xe9, 0x0a, __u32)
#define PN8XT_SECURE_TIMER_SESSION _IOW(0xe9, 0x0b, __u32)

#define P73_SET_SPI_PWR _IOW(0xea, 0x04, __u32)
#define P73_GET_SPI_STATUS _IOR(0xea, 0x05, __u32)
#define P73_GET_ACCESS _IOW(0xea, 0x07, __u32)
#define P73_SET_PWR_SCM _IOW(0xea, 0x08, __u32)
#define P73_SET_DN_STATUS _IOW(0xea, 0x09, __u32)
#define P73_INHIBIT_PWR_CNTRL _IOW(0xea, 0x0a, __u32)

struct pn8xt_power *pn8xt_power_create(struct gpio_desc *enable, struct gpio_desc *download,
				       struct gpio_desc *ese_enable);
void pn8xt_power_stop(struct pn8xt_power *power);
void pn8xt_power_destroy(struct pn8xt_power *power);
bool pn8xt_nfc_powered(const struct pn8xt_power *power);
long pn8xt_power_ioctl(struct pn8xt_power *power, unsigned int cmd, unsigned long arg);

struct pn8xt_nfc *pn8xt_nfc_get_peer(struct device *dev);
void pn8xt_nfc_put(struct pn8xt_nfc *nfc);
long pn8xt_nfc_ioctl(struct pn8xt_nfc *nfc, unsigned int cmd, unsigned long arg);

extern struct spi_driver pn8xt_ese_driver;

#endif
