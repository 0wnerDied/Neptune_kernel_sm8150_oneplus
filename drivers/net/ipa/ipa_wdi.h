/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IPA_WDI_H_
#define _IPA_WDI_H_

struct ipa;
struct platform_device;

int ipa_wdi2_init(struct ipa *ipa, struct platform_device *pdev);
void ipa_wdi2_exit(struct ipa *ipa);
void ipa_wdi2_notify_ready(struct ipa *ipa);
bool ipa_wdi2_rx_is_source(struct ipa *ipa, u32 endpoint);
void ipa_wdi2_rx(struct ipa *ipa, const void *data, u32 len, u32 metadata);
int ipa_wdi2_write_qmap_id(struct ipa *ipa, u32 endpoint, u8 qmap_id);

#endif /* _IPA_WDI_H_ */
