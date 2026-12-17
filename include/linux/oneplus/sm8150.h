/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ONEPLUS_SM8150_H
#define _LINUX_ONEPLUS_SM8150_H

#include <linux/of.h>
#include <linux/sizes.h>

#define ONEPLUS_SM8150_IPA_COUNTER	0x0c220000
#define ONEPLUS_SM8150_IPA_COUNTER_SIZE	SZ_8K

static inline bool oneplus_op7_pro_machine(void)
{
	return of_machine_is_compatible("oneplus,guacamole");
}

static inline bool oneplus_op7_machine(void)
{
	return of_machine_is_compatible("oneplus,guacamoleb");
}

static inline bool oneplus_sm8150_machine(void)
{
	/* Older OnePlus 7 Pro DTBs predate the family compatible. */
	return of_machine_is_compatible("oneplus,sm8150") ||
	       oneplus_op7_pro_machine();
}

static inline bool oneplus_sm8150_ipa_has_counter(const struct device_node *np)
{
	return IS_ENABLED(CONFIG_ARM64_4K_PAGES) &&
	       of_device_is_compatible(np, "qcom,sm8150-ipa") &&
	       oneplus_sm8150_machine();
}

/* ICE assigns these codes only on the Tavil Headset Jack input. */
enum oneplus_headset_switch {
	ONEPLUS_SW_HPHL_OVERCURRENT = 0x10,
	ONEPLUS_SW_HPHR_OVERCURRENT = 0x11,
};

struct input_dev;

#if IS_REACHABLE(CONFIG_POWER_RESET_QCOM_PON)
struct input_dev *oneplus_sm8150_pon_input(struct device *parent);
#else
static inline struct input_dev *oneplus_sm8150_pon_input(struct device *parent)
{
	return NULL;
}
#endif

#ifdef CONFIG_ONEPLUS_SM8150_ICE_MEMORY
struct cred;
void oneplus_ice_memory_probe_rom(void);
bool oneplus_ice_memory_active(void);
void oneplus_ice_memory_on_initial_policy_load(void);
void selinux_oneplus_ice_set_cred_sid(struct cred *cred, u32 sid);
#else
static inline void oneplus_ice_memory_probe_rom(void)
{
}

static inline bool oneplus_ice_memory_active(void)
{
	return false;
}

static inline void oneplus_ice_memory_on_initial_policy_load(void)
{
}
#endif

#ifdef CONFIG_ZRAM_ONEPLUS_VBSWAP
bool oneplus_vbswap_reclaim_ok(void);
#else
static inline bool oneplus_vbswap_reclaim_ok(void)
{
	return true;
}
#endif

struct devfreq_dev_profile;

int oneplus_sm8150_revision(void);
int oneplus_sm8150_bw_table(struct device *dev, bool ddr,
			    struct devfreq_dev_profile *profile);
int oneplus_sm8150_select_iommus(struct device_node *parent);
int oneplus_sm8150_select_tbus(struct device_node *parent);

struct clk;
int oneplus_sm8150_ipa_set_qos(struct device *dev, struct clk *core);

#if IS_REACHABLE(CONFIG_DRM_MSM) && IS_ENABLED(CONFIG_DRM_MSM_DPU)
void oneplus_sm8150_dpu_read_roi_state(u64 *roi_gen, bool *roi_sec);
#else
static inline void oneplus_sm8150_dpu_read_roi_state(u64 *roi_gen,
						     bool *roi_sec)
{
	*roi_gen = 0;
	*roi_sec = false;
}
#endif

#if IS_ENABLED(CONFIG_ARCH_QCOM)
extern bool sm8150_boost_active;
void sm8150_touch_frame_kick(void);
void sm8150_wake_transition_boost(unsigned int duration_ms);

static inline bool sm8150_interaction_active(void)
{
	return unlikely(READ_ONCE(sm8150_boost_active));
}
#else
static inline void sm8150_touch_frame_kick(void) {}
static inline void sm8150_wake_transition_boost(unsigned int duration_ms) {}

static inline bool sm8150_interaction_active(void)
{
	return false;
}
#endif

#endif
