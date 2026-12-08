/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _ICNSS_PDR_H_
#define _ICNSS_PDR_H_

#include <linux/mutex.h>

struct pdr_handle;
struct pdr_service;

struct icnss_pdr {
	struct mutex lock;
	struct pdr_handle *handle;
	struct pdr_service *service;
};

int icnss_pdr_start(struct icnss_pdr *pdr,
		    void (*status)(int state, char *path, void *data), void *data);
void icnss_pdr_stop(struct icnss_pdr *pdr);
int icnss_pdr_restart(struct icnss_pdr *pdr);

#endif /* _ICNSS_PDR_H_ */
