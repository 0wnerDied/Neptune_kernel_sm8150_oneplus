/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_SUBSYS_MODEM_H
#define QCOM_SUBSYS_MODEM_H

#include <linux/types.h>

struct qcom_subsys_modem;
struct rproc;

#ifdef CONFIG_QCOM_Q6V5_PAS_SUBSYS_MODEM
struct qcom_subsys_modem *
qcom_subsys_modem_register(struct rproc *rproc, unsigned int id);
void qcom_subsys_modem_unregister(struct qcom_subsys_modem *modem);
#else
static inline struct qcom_subsys_modem *
qcom_subsys_modem_register(struct rproc *rproc, unsigned int id)
{
	return NULL;
}

static inline void qcom_subsys_modem_unregister(struct qcom_subsys_modem *modem)
{
}
#endif

#endif
