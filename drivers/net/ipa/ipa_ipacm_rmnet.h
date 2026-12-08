/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_RMNET_H_
#define _IPA_IPACM_RMNET_H_

#include <linux/types.h>

struct ipa;
struct ipa_ipacm_header;
struct ipa_ipacm_query_interface;
struct ipa_ipacm_query_props;

bool ipa_ipacm_rmnet_mux(struct ipa *ipa, const char *name, u8 *mux_id);
int ipa_ipacm_rmnet_query(struct ipa *ipa, struct ipa_ipacm_query_interface *query);
int ipa_ipacm_rmnet_props(struct ipa *ipa, const struct ipa_ipacm_query_props *query,
			 void __user *arg, bool tx);
int ipa_ipacm_rmnet_header(struct ipa *ipa, const char *name, struct ipa_ipacm_header *header);

#endif /* _IPA_IPACM_RMNET_H_ */
