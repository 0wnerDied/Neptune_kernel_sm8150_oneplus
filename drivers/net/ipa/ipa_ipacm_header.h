/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_IPACM_HEADER_H_
#define _IPA_IPACM_HEADER_H_

#include <linux/types.h>

struct ipa;
struct ipa_ipacm_header;

#define IPA_IPACM_HDR_MAX_LEN	64

const struct ipa_ipacm_header *ipa_ipacm_header_find(struct ipa *ipa, const char *name);
int ipa_ipacm_header_pin(struct ipa *ipa, u32 handle, u16 *word);
const struct ipa_ipacm_header *ipa_ipacm_header_pin_data(struct ipa *ipa, u32 handle);
void ipa_ipacm_header_unpin(struct ipa *ipa, u32 handle);
int ipa_ipacm_header_enable(struct ipa *ipa);
int ipa_ipacm_header_cleanup(struct ipa *ipa);
long ipa_ipacm_header_ioctl(struct ipa *ipa, unsigned int cmd, unsigned long arg,
			    void __user *argp, unsigned int ptr_size);
void ipa_ipacm_header_exit(struct ipa *ipa);

#endif /* _IPA_IPACM_HEADER_H_ */
