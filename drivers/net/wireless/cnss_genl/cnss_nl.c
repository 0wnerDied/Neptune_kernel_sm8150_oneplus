// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2018-2020 The Linux Foundation. All rights reserved. */

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/srcu.h>
#include <net/cnss_nl.h>
#include <net/genetlink.h>

#define CNSS_GENL_FAMILY_NAME		"cnss-genl"
#define CNSS_GENL_MCAST_GROUP_NAME	"cnss-genl-grp"
#define CNSS_GENL_VERSION		1
#define CNSS_GENL_DATA_LEN_MAX		(15 * 1024)
#define CNSS_GENL_STR_LEN_MAX		16

enum cnss_genl_attr {
	CNSS_GENL_ATTR_MSG_UNSPEC,
	CNSS_GENL_ATTR_MSG_TYPE,
	CNSS_GENL_ATTR_MSG_FILE_NAME,
	CNSS_GENL_ATTR_MSG_TOTAL_SIZE,
	CNSS_GENL_ATTR_MSG_SEG_ID,
	CNSS_GENL_ATTR_MSG_END,
	CNSS_GENL_ATTR_MSG_DATA_LEN,
	CNSS_GENL_ATTR_MSG_DATA,
	__CNSS_GENL_ATTR_MAX,
};

#define CNSS_GENL_ATTR_MAX (__CNSS_GENL_ATTR_MAX - 1)

enum cnss_genl_cmd {
	CNSS_GENL_CMD_UNSPEC,
	CNSS_GENL_CMD_MSG,
	__CNSS_GENL_CMD_MAX,
};

struct cld80211_handler {
	cld80211_cb cb;
	void *ctx;
};

static DEFINE_MUTEX(cld80211_handler_lock);
DEFINE_STATIC_SRCU(cld80211_srcu);
static struct cld80211_handler __rcu *handlers[CLD80211_MAX_COMMANDS];

static const struct genl_multicast_group cld80211_groups[] = {
	[CLD80211_MCGRP_SVC_MSGS] = { .name = "svc_msgs" },
	[CLD80211_MCGRP_HOST_LOGS] = { .name = "host_logs" },
	[CLD80211_MCGRP_FW_LOGS] = { .name = "fw_logs" },
	[CLD80211_MCGRP_PER_PKT_STATS] = { .name = "per_pkt_stats" },
	[CLD80211_MCGRP_DIAG_EVENTS] = { .name = "diag_events" },
	[CLD80211_MCGRP_FATAL_EVENTS] = { .name = "fatal_events" },
	[CLD80211_MCGRP_OEM_MSGS] = { .name = "oem_msgs" },
};

static const struct nla_policy cld80211_vendor_policy[CLD80211_ATTR_MAX + 1] = {
	[CLD80211_ATTR_VENDOR_DATA] = { .type = NLA_REJECT },
	[CLD80211_ATTR_DATA] = { .type = NLA_BINARY, .len = CLD80211_MAX_NL_DATA },
	[CLD80211_ATTR_META_DATA] = {
		.type = NLA_BINARY, .len = CLD80211_MAX_NL_DATA,
	},
	[CLD80211_ATTR_CMD] = { .type = NLA_U32 },
	[CLD80211_ATTR_CMD_TAG_DATA] = { .type = NLA_NESTED },
};

static const struct nla_policy cld80211_policy[CLD80211_ATTR_MAX + 1] = {
	[CLD80211_ATTR_VENDOR_DATA] = NLA_POLICY_NESTED(cld80211_vendor_policy),
	[CLD80211_ATTR_DATA] = { .type = NLA_REJECT },
	[CLD80211_ATTR_META_DATA] = { .type = NLA_REJECT },
	[CLD80211_ATTR_CMD] = { .type = NLA_REJECT },
	[CLD80211_ATTR_CMD_TAG_DATA] = { .type = NLA_REJECT },
};

static bool cld80211_valid_cmd(u8 cmd)
{
	return cmd && cmd <= ARRAY_SIZE(handlers);
}

static void cld80211_replace_handler(u8 cmd, struct cld80211_handler *handler)
{
	struct cld80211_handler *old;

	mutex_lock(&cld80211_handler_lock);
	old = rcu_replace_pointer(handlers[cmd - 1], handler,
				  lockdep_is_held(&cld80211_handler_lock));
	mutex_unlock(&cld80211_handler_lock);

	/* Wait for callbacks before the owner releases their context. */
	if (old) {
		synchronize_srcu(&cld80211_srcu);
		kfree(old);
	}
}

int register_cld_cmd_cb(u8 cmd_id, cld80211_cb cb, void *ctx)
{
	struct cld80211_handler *handler;

	if (!cld80211_valid_cmd(cmd_id) || !cb)
		return -EINVAL;

	handler = kmalloc_obj(*handler);
	if (!handler)
		return -ENOMEM;

	handler->cb = cb;
	handler->ctx = ctx;
	cld80211_replace_handler(cmd_id, handler);

	return 0;
}
EXPORT_SYMBOL(register_cld_cmd_cb);

int deregister_cld_cmd_cb(u8 cmd_id)
{
	if (!cld80211_valid_cmd(cmd_id))
		return -EINVAL;

	cld80211_replace_handler(cmd_id, NULL);

	return 0;
}
EXPORT_SYMBOL(deregister_cld_cmd_cb);

static int cld80211_doit(struct sk_buff *skb, struct genl_info *info)
{
	u8 cmd = info->genlhdr->cmd;
	struct cld80211_handler *handler;
	struct nlattr *data;
	int index;
	int ret = -EOPNOTSUPP;

	if (!cld80211_valid_cmd(cmd))
		return -EOPNOTSUPP;

	data = info->attrs[CLD80211_ATTR_VENDOR_DATA];
	if (!data)
		return -EINVAL;

	index = srcu_read_lock(&cld80211_srcu);
	handler = srcu_dereference(handlers[cmd - 1], &cld80211_srcu);
	if (handler) {
		handler->cb(nla_data(data), nla_len(data), handler->ctx,
			    info->snd_portid);
		ret = 0;
	}
	srcu_read_unlock(&cld80211_srcu, index);

	return ret;
}

static struct genl_small_ops cld80211_ops[CLD80211_MAX_COMMANDS];

static struct genl_family cld80211_family __ro_after_init = {
	.name = "cld80211",
	.version = 1,
	.maxattr = CLD80211_ATTR_MAX,
	.policy = cld80211_policy,
	.netnsok = true,
	.module = THIS_MODULE,
	.small_ops = cld80211_ops,
	.n_small_ops = ARRAY_SIZE(cld80211_ops),
	.mcgrps = cld80211_groups,
	.n_mcgrps = ARRAY_SIZE(cld80211_groups),
};

struct genl_family *cld80211_get_genl_family(void)
{
	return &cld80211_family;
}
EXPORT_SYMBOL(cld80211_get_genl_family);

static const struct genl_multicast_group cnss_genl_groups[] = {
	{ .name = CNSS_GENL_MCAST_GROUP_NAME },
};

static const struct nla_policy cnss_genl_policy[CNSS_GENL_ATTR_MAX + 1] = {
	[CNSS_GENL_ATTR_MSG_TYPE] = { .type = NLA_U8 },
	[CNSS_GENL_ATTR_MSG_FILE_NAME] = {
		.type = NLA_NUL_STRING,
		.len = CNSS_GENL_STR_LEN_MAX,
	},
	[CNSS_GENL_ATTR_MSG_TOTAL_SIZE] = { .type = NLA_U32 },
	[CNSS_GENL_ATTR_MSG_SEG_ID] = { .type = NLA_U32 },
	[CNSS_GENL_ATTR_MSG_END] = { .type = NLA_U8 },
	[CNSS_GENL_ATTR_MSG_DATA_LEN] = { .type = NLA_U32 },
	[CNSS_GENL_ATTR_MSG_DATA] = {
		.type = NLA_BINARY,
		.len = CNSS_GENL_DATA_LEN_MAX,
	},
};

static int cnss_genl_process_msg(struct sk_buff *skb, struct genl_info *info)
{
	return 0;
}

static const struct genl_small_ops cnss_genl_ops[] = {
	{
		.cmd = CNSS_GENL_CMD_MSG,
		.doit = cnss_genl_process_msg,
	},
};

static struct genl_family cnss_genl_family __ro_after_init = {
	.name = CNSS_GENL_FAMILY_NAME,
	.version = CNSS_GENL_VERSION,
	.maxattr = CNSS_GENL_ATTR_MAX,
	.policy = cnss_genl_policy,
	.netnsok = true,
	.module = THIS_MODULE,
	.small_ops = cnss_genl_ops,
	.n_small_ops = ARRAY_SIZE(cnss_genl_ops),
	.mcgrps = cnss_genl_groups,
	.n_mcgrps = ARRAY_SIZE(cnss_genl_groups),
};

static int __init cld80211_init(void)
{
	int err, i;

	for (i = 0; i < ARRAY_SIZE(cld80211_ops); i++) {
		cld80211_ops[i].cmd = i + 1;
		cld80211_ops[i].flags = GENL_ADMIN_PERM;
		cld80211_ops[i].doit = cld80211_doit;
	}

	err = genl_register_family(&cld80211_family);
	if (err)
		return err;

	err = genl_register_family(&cnss_genl_family);
	if (err) {
		genl_unregister_family(&cld80211_family);
		return err;
	}

	return 0;
}
module_init(cld80211_init);

static void __exit cld80211_exit(void)
{
	int i;

	genl_unregister_family(&cnss_genl_family);
	genl_unregister_family(&cld80211_family);
	for (i = 1; i <= ARRAY_SIZE(handlers); i++)
		cld80211_replace_handler(i, NULL);
}
module_exit(cld80211_exit);

MODULE_DESCRIPTION("Qualcomm CNSS generic netlink transport");
MODULE_LICENSE("GPL");
