// SPDX-License-Identifier: GPL-2.0-only
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/soc/qcom/pdr.h>

#include "icnss_pdr.h"

int icnss_pdr_start(struct icnss_pdr *pdr,
		    void (*status)(int state, char *path, void *data), void *data)
{
	struct pdr_handle *handle;
	struct pdr_service *service;

	guard(mutex)(&pdr->lock);
	if (pdr->handle)
		return -EALREADY;

	handle = pdr_handle_alloc(status, data);
	if (IS_ERR(handle))
		return PTR_ERR(handle);

	service = pdr_add_lookup(handle, "wlan/fw", "msm/modem/wlan_pd");
	if (IS_ERR(service)) {
		pdr_handle_release(handle);
		return PTR_ERR(service);
	}

	pdr->handle = handle;
	pdr->service = service;
	return 0;
}

void icnss_pdr_stop(struct icnss_pdr *pdr)
{
	struct pdr_handle *handle;

	mutex_lock(&pdr->lock);
	handle = pdr->handle;
	pdr->service = NULL;
	pdr->handle = NULL;
	mutex_unlock(&pdr->lock);

	if (handle)
		pdr_handle_release(handle);
}

int icnss_pdr_restart(struct icnss_pdr *pdr)
{
	guard(mutex)(&pdr->lock);
	if (!pdr->handle)
		return -EOPNOTSUPP;

	return pdr_restart_pd(pdr->handle, pdr->service);
}
