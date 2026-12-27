// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM8150 read-only 4-plane hardware state snapshot audit driver.
 *
 * All MMIO apertures, register offsets, GDSCR/CBCR parent gates, and SPMI
 * peripheral definitions are sourced exclusively from the mechanically
 * generated sm8150_hw_audit_tables.h whitelist.
 */

#define pr_fmt(fmt) "sm8150_hw_audit: " fmt

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <linux/spinlock.h>
#include <linux/spmi.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <clocksource/arm_arch_timer.h>
#include <soc/qcom/cmd-db.h>

#include "rpmh-internal.h"
#include "sm8150_hw_audit_tables.h"

#define SM8150_AUDIT_QTIMER_HZ		19200000ULL
#define SM8150_AUDIT_TICKS_PER_MS	19200ULL
#define SM8150_AUDIT_MAX_PPID		4096U
#define SM8150_AUDIT_INVALID_APID	0xffffU
#define SM8150_AUDIT_MAX_SIDS		16U
#define SM8150_AUDIT_MAX_WS_SNAP	256U
#define SM8150_AUDIT_WS_NAME_LEN	48U
#define SM8150_AUDIT_MAX_WAKE_IRQS	32U
#define SM8150_AUDIT_MAX_GRACE_SEC	3600U
#define SM8150_AUDIT_MAX_SPI		1024U
#define SM8150_AUDIT_SPMI_VER_V5_MIN	0x50000000U
#define SM8150_AUDIT_SPMI_OBSRVR_STS	0x0008U
#define SM8150_AUDIT_SPMI_STS_DENIED	BIT(2)
#define SM8150_AUDIT_RSC_MAX_CACHE_REQS	128U

enum spmi_read_status {
	SPMI_ST_OK = 0,
	SPMI_ST_UNMAPPED,
	SPMI_ST_NO_DEV,
	SPMI_ST_DENIED,
	SPMI_ST_ERR,
};

enum unplugged_session_state {
	UNPLUGGED_IDLE = 0,
	UNPLUGGED_GRACE_PENDING,
	UNPLUGGED_ACTIVE,
	UNPLUGGED_COMPLETED,
};

enum audit_gate_reason {
	AUDIT_GATE_NONE = 0,
	AUDIT_GATE_UNMAPPED,
	AUDIT_GATE_ATOMIC_CTX,
	AUDIT_GATE_DYNAMIC_PM,
	AUDIT_GATE_RPM_INACTIVE,
	AUDIT_GATE_MMIO_FAIL,
};

struct smem_subsys_def {
	const char *name;
	u32 item;
	u32 pid;
};

static const struct smem_subsys_def sm8150_audit_subsystems[] = {
	{ "modem", 605, 1 },
	{ "adsp", 606, 2 },
	{ "cdsp", 607, 5 },
	{ "slpi", 608, 3 },
	{ "gpu", 609, 0 },
	{ "display", 610, 0 },
	{ "adsp_island", 613, 2 },
	{ "slpi_island", 613, 3 },
	{ "apss", 631, QCOM_SMEM_HOST_ANY },
};

struct aoss_sleep_rec {
	u32 stat_type;
	u32 count;
	u64 last_entered_at;
	u64 last_exited_at;
	u64 accumulated_duration;
};

struct aoss_snapshot {
	u32 ptr_offset;
	u32 cmddb_pa;
	u32 cmddb_size;
	u32 magic;
	u32 record_count;
	struct aoss_sleep_rec rec[SM8150_AUDIT_AOSS_REC_COUNT];
	bool subsys_valid[ARRAY_SIZE(sm8150_audit_subsystems)];
	struct aoss_sleep_rec subsys[ARRAY_SIZE(sm8150_audit_subsystems)];
};

struct rsc_cmd_snap {
	u32 msgid;
	u32 addr;
	u32 data;
	u32 status;
	u32 resp_data;
};

struct rsc_tcs_snap {
	u32 control;
	u32 status;
	u32 cmd_enable;
	struct rsc_cmd_snap cmd[SM8150_AUDIT_RSC_NUM_CMDS];
};

struct rsc_cache_req_snap {
	u32 addr;
	u32 sleep_val;
	u32 wake_val;
};

struct rsc_snapshot {
	u32 glob_drv_id;
	u32 glob_solver_cfg;
	u32 glob_prnt_chld;
	u32 drv2_id;
	u32 ctl_tcs_hi;
	u32 ctl_tcs_lo;
	u32 irq_enable;
	u32 irq_status;
	u32 wait_cmpl;
	struct rsc_tcs_snap tcs[SM8150_AUDIT_RSC_NUM_TCS];
	bool cache_valid;
	bool cache_dirty;
	bool cache_truncated;
	u32 cache_req_count;
	struct rsc_cache_req_snap cache_reqs[SM8150_AUDIT_RSC_MAX_CACHE_REQS];
};

struct spmi_reg_snap {
	u8 status;
	s8 rc;
	u16 apid;
	u32 obsrvr_cfg;
	u8 type;
	u8 subtype;
	u8 status1;
	u8 vset_lb;
	u8 vset_ub;
	u8 vset_valid_lb;
	u8 vset_valid_ub;
	u8 mode_ctl;
	u8 en_ctl;
	u8 tail_val;
};

struct spmi_clk_snap {
	u8 status;
	s8 rc;
	u16 apid;
	u32 obsrvr_cfg;
	u8 type;
	u8 subtype;
	u8 status1;
	u8 div_ctl1;
	u8 pc_ctl;
	u8 en_ctl;
	u8 pd_ctl;
};

struct cc_block_snap {
	bool gated_off;
	u32 fail_gate_pa;
	u32 fail_gate_val;
};

struct smmu_cb_snap {
	bool valid;
	u32 sctlr;
	u32 fsr;
	u32 fsynr0;
};

struct apps_smmu_snap {
	u32 scr0;
	u32 idr0;
	u32 idr1;
	u32 sgfsr;
	u32 sgfsynr0;
	u32 sgfsynr1;
	u32 num_smrg;
	u32 num_cb;
	u32 smr[SM8150_AUDIT_APPS_SMMU_MAX_SMR];
	u32 s2cr[SM8150_AUDIT_APPS_SMMU_MAX_SMR];
	struct smmu_cb_snap cb[SM8150_AUDIT_APPS_SMMU_MAX_CB];
};

struct adreno_smmu_snap {
	bool gated_off;
	u8 gate_reason;
	u32 fail_gate_pa;
	u32 fail_gate_val;
	struct smmu_cb_snap cb[SM8150_AUDIT_ADRENO_NUM_CB];
};

struct llcc_slice_snap {
	u32 status;
	u32 attr0;
	u32 attr1;
};

struct llcc_snap {
	u32 hw_info;
	u32 common_status0;
	u32 dis_cap_alloc;
	u32 pcb_act;
	struct llcc_slice_snap slice[SM8150_AUDIT_LLCC_NUM_SLICES];
};

struct epss_dom_snap {
	u32 enable;
	u32 dcvs_ctrl;
	u32 current_vote;
	u32 perf_state;
};

struct noc_port_snap {
	bool gated_off;
	u8 gate_reason;
	u32 fail_gate_pa;
	u32 fail_gate_val;
	u32 coreid;
	u32 revid;
	u32 mainctl_lo;
	u32 mainctl_hi;
	u32 limitbw_lo;
	u32 shaping_lo;
};

struct pdc_snap {
	u32 version;
	u32 irq_param;
	u32 irq_enable[SM8150_AUDIT_PDC_IRQ_EN_BANKS];
	u32 irq_cfg[SM8150_AUDIT_PDC_NUM_PINS];
};

struct gicd_snap {
	u32 ctlr;
	u32 typer;
	u32 isenabler[SM8150_AUDIT_GICD_NUM_BANKS];
	u32 ispendr[SM8150_AUDIT_GICD_NUM_BANKS];
	u32 isactiver[SM8150_AUDIT_GICD_NUM_BANKS];
};

struct gicr_cpu_snap {
	u32 waker;
	u32 isenabler0;
	u32 ispendr0;
	u32 isactiver0;
};

struct hw_audit_snapshot {
	bool valid;
	const char *capture_point;
	u64 boottime_ns;
	u64 arch_timer_cnt;

	/* Plane 1 */
	struct aoss_snapshot aoss;
	u32 pdc_glob_active;
	u32 pdc_glob_qdss;
	struct rsc_snapshot rsc;
	u32 spmi_hw_ver;
	u32 spmi_num_apids;
	struct spmi_reg_snap spmi_regs[ARRAY_SIZE(sm8150_audit_spmi_regs)];
	struct spmi_clk_snap spmi_clks[ARRAY_SIZE(sm8150_audit_spmi_clks)];

	/* Plane 2 */
	u32 gcc_vals[ARRAY_SIZE(sm8150_audit_gcc_regs)];
	struct cc_block_snap gpucc_hdr;
	u32 gpucc_vals[ARRAY_SIZE(sm8150_audit_gpucc_regs)];
	struct cc_block_snap videocc_hdr;
	u32 videocc_vals[ARRAY_SIZE(sm8150_audit_videocc_regs)];
	struct cc_block_snap camcc_hdr;
	u32 camcc_vals[ARRAY_SIZE(sm8150_audit_camcc_regs)];
	struct cc_block_snap dispcc_hdr;
	u32 dispcc_vals[ARRAY_SIZE(sm8150_audit_dispcc_regs)];
	u32 refgen_bias_en;
	u32 refgen_bg_ctrl;

	/* Plane 3 */
	struct apps_smmu_snap apps_smmu;
	struct adreno_smmu_snap adreno_smmu;
	struct llcc_snap llcc;
	struct epss_dom_snap epss[ARRAY_SIZE(sm8150_audit_epss_domains)];
	struct noc_port_snap noc[ARRAY_SIZE(sm8150_audit_noc_ports)];

	/* Plane 4 */
	struct pdc_snap pdc;
	struct gicd_snap gicd;
	struct gicr_cpu_snap gicr[SM8150_AUDIT_GICR_NUM_CPUS];
};

struct wake_post_snap {
	bool valid;
	u64 arch_timer_cnt;
	unsigned int wakeup_irq;
	struct aoss_snapshot aoss;
	struct rsc_snapshot rsc;
	u32 gicd_ispendr[SM8150_AUDIT_GICD_NUM_BANKS];
	u32 gicr_ispendr0[SM8150_AUDIT_GICR_NUM_CPUS];
};

struct battery_snap {
	bool valid;
	bool charge_counter_valid;
	s64 charge_counter_uah;
	bool voltage_valid;
	s64 voltage_uv;
	bool current_valid;
	s64 current_ua;
	bool capacity_valid;
	int capacity;
	bool status_valid;
	int status;
};

struct ws_entry_snap {
	char name[SM8150_AUDIT_WS_NAME_LEN];
	unsigned long active_count;
	unsigned long event_count;
	unsigned long wakeup_count;
	unsigned long expire_count;
	s64 total_time_ms;
	s64 prevent_sleep_time_ms;
	bool active;
};

struct ws_delta_row {
	char name[SM8150_AUDIT_WS_NAME_LEN];
	unsigned long delta_active_count;
	unsigned long delta_event_count;
	unsigned long delta_wakeup_count;
	unsigned long delta_expire_count;
	s64 delta_total_time_ms;
	s64 delta_prevent_sleep_ms;
	bool active_at_end;
};

struct suspend_stats_snap {
	unsigned int success;
	unsigned int fail;
	u64 last_hw_sleep;
	u64 total_hw_sleep;
	u64 max_hw_sleep;
	unsigned int step_failures[SUSPEND_NR_STEPS];
};

struct unplugged_baseline {
	u64 boottime_ns;
	u64 arch_timer_cnt;
	struct aoss_snapshot aoss;
	struct suspend_stats_snap sstats;
	struct battery_snap batt;
	u32 ws_count;
	struct ws_entry_snap ws[SM8150_AUDIT_MAX_WS_SNAP];
};

struct wake_irq_hit {
	unsigned int irq;
	u32 hits;
};

struct cmddb_map_entry {
	u32 addr;
	const char *name;
};

struct sm8150_audit_ctx {
	struct dentry *dbg_dir;
	struct mutex ctrl_lock; /* serializes work cancellation */
	struct mutex data_lock; /* protects snapshot and session state */

	/* Mapped safe MMIO apertures */
	void __iomem *aoss_s15;
	void __iomem *pdc_global;
	void __iomem *rsc_glob;
	void __iomem *rsc_drv2;
	struct device *rsc_dev;
	struct rsc_drv *rsc_drv;
	void __iomem *spmi_core;
	void __iomem *spmi_obsrvr;
	void __iomem *gcc_runs[ARRAY_SIZE(sm8150_audit_gcc_runs)];
	void __iomem *gpucc_aps[ARRAY_SIZE(sm8150_audit_gpucc_apertures)];
	void __iomem *videocc;
	void __iomem *camcc;
	void __iomem *dispcc;
	void __iomem *refgen;
	void __iomem *apps_smmu_gr;
	void __iomem *apps_smmu_cb;
	void __iomem *adreno_cb;
	void __iomem *llcc_trp;
	void __iomem *llcc_cmn;
	void __iomem *epss[ARRAY_SIZE(sm8150_audit_epss_domains)];
	void __iomem *noc_pages[ARRAY_SIZE(sm8150_audit_noc_pages)];
	void __iomem *pdc_apps;
	void __iomem *gicd;
	void __iomem *gicr;

	/* SPMI lookup & observer denial cache */
	u32 spmi_hw_ver;
	u32 spmi_num_apids;
	u16 ppid_to_apid[SM8150_AUDIT_MAX_PPID];
	struct spmi_device *sdevs[SM8150_AUDIT_MAX_SIDS];
	bool spmi_reg_denied[ARRAY_SIZE(sm8150_audit_spmi_regs)];
	bool spmi_clk_denied[ARRAY_SIZE(sm8150_audit_spmi_clks)];

	/* CMD-DB resolved address map */
	bool cmddb_loaded;
	u32 cmddb_count;
	struct cmddb_map_entry cmddb_map[ARRAY_SIZE(sm8150_audit_cmddb_names)];

	/* Pre-allocated atomic-safe capture buffers */
	bool s2idle_armed;
	bool s2idle_need_resume;
	struct hw_audit_snapshot s2idle_snap;
	struct wake_post_snap s2idle_post;

	/* Unplugged standby capture state */
	u32 unplugged_grace_sec;
	int unplugged_state;
	bool unplugged_need_resume;
	u32 unplugged_entries;
	u32 unplugged_resumes;
	struct delayed_work unplugged_work;
	struct unplugged_baseline unplugged_start;
	struct unplugged_baseline unplugged_end;
	struct hw_audit_snapshot unplugged_first_snap;
	bool unplugged_post_rsc_valid;
	struct rsc_snapshot unplugged_post_rsc;
	u32 wake_gicd_or[SM8150_AUDIT_GICD_NUM_BANKS];
	u32 wake_spi_hits[SM8150_AUDIT_MAX_SPI];
	u32 wake_gicr_hits[SM8150_AUDIT_GICR_NUM_CPUS][32];
	u32 wake_irq_count;
	struct wake_irq_hit wake_irqs[SM8150_AUDIT_MAX_WAKE_IRQS];
	u32 ws_delta_count;
	struct ws_delta_row ws_deltas[SM8150_AUDIT_MAX_WS_SNAP];

	/* Modem SSR capture state */
	bool ssr_armed;
	bool ssr_crashed;
	int ssr_crash_type;
	void *ssr_handle;
	struct notifier_block ssr_nb;
	struct hw_audit_snapshot ssr_before;
	struct hw_audit_snapshot ssr_after;

	struct syscore syscore;
};

static struct sm8150_audit_ctx *audit_ctx;

static u64 audit_read_qword_io(void __iomem *addr)
{
	u32 lo = readl_relaxed(addr);
	u32 hi = readl_relaxed(addr + 4);

	return ((u64)hi << 32) | lo;
}

static u64 audit_ticks_to_ms(u64 ticks)
{
	return div_u64(ticks, SM8150_AUDIT_TICKS_PER_MS);
}

static int audit_pdc_pin_to_spi(u32 pin)
{
	if (pin < 94U)
		return 480 + pin;
	if (pin < 125U)
		return 609 + (pin - 94U);
	if (pin == 125U)
		return 63;
	return -1;
}

static void audit_load_cmddb(struct sm8150_audit_ctx *ctx)
{
	size_t i;

	if (ctx->cmddb_loaded || cmd_db_ready())
		return;

	ctx->cmddb_count = 0;
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_cmddb_names); i++) {
		const char *name = sm8150_audit_cmddb_names[i];
		u32 addr = cmd_db_read_addr(name);

		if (addr) {
			ctx->cmddb_map[ctx->cmddb_count].addr = addr;
			ctx->cmddb_map[ctx->cmddb_count].name = name;
			ctx->cmddb_count++;
		}
	}
	ctx->cmddb_loaded = true;
}

static void audit_resolve_cmddb(const struct sm8150_audit_ctx *ctx,
				u32 addr, char *buf, size_t len)
{
	u32 i;
	u32 slv = (addr >> 16) & 0xfU;

	for (i = 0; i < ctx->cmddb_count; i++) {
		if (ctx->cmddb_map[i].addr == addr) {
			strscpy(buf, ctx->cmddb_map[i].name, len);
			return;
		}
	}

	if (slv == CMD_DB_HW_VRM) {
		u32 base = addr & ~0xfU;
		u32 sub = addr & 0xfU;
		const char *suffix;

		switch (sub) {
		case 0x0U:
			suffix = ".v";
			break;
		case 0x4U:
			suffix = ".en";
			break;
		case 0x8U:
			suffix = ".mode";
			break;
		case 0xcU:
			suffix = ".hr";
			break;
		default:
			suffix = NULL;
			break;
		}

		for (i = 0; i < ctx->cmddb_count; i++) {
			if (ctx->cmddb_map[i].addr == base) {
				if (suffix)
					scnprintf(buf, len, "%s%s",
						  ctx->cmddb_map[i].name,
						  suffix);
				else
					scnprintf(buf, len, "%s+0x%x",
						  ctx->cmddb_map[i].name, sub);
				return;
			}
		}
	}

	strscpy(buf, "unknown", len);
}

static void audit_init_spmi(struct sm8150_audit_ctx *ctx)
{
	struct device_node *np, *child;
	u32 apid;

	memset(ctx->ppid_to_apid, 0xff, sizeof(ctx->ppid_to_apid));

	if (ctx->spmi_core) {
		u32 feat;

		ctx->spmi_hw_ver =
			readl_relaxed(ctx->spmi_core + SM8150_AUDIT_SPMI_HW_VER_OFF);
		feat = readl_relaxed(ctx->spmi_core + SM8150_AUDIT_SPMI_FEATURES_OFF);
		ctx->spmi_num_apids = min_t(u32, feat & GENMASK(10, 0),
					    SM8150_AUDIT_SPMI_MAX_APIDS);

		for (apid = 0; apid < ctx->spmi_num_apids; apid++) {
			u32 off = SM8150_AUDIT_SPMI_APID_MAP_OFF + 4U * apid;
			u32 val;
			u16 ppid;

			if (off + 4U > SM8150_AUDIT_SPMI_CORE_SIZE)
				break;
			val = readl_relaxed(ctx->spmi_core + off);
			if (!val)
				continue;
			ppid = (val >> 8) & 0xfffU;
			if (ppid >= SM8150_AUDIT_MAX_PPID)
				continue;
			if (ctx->ppid_to_apid[ppid] == SM8150_AUDIT_INVALID_APID)
				ctx->ppid_to_apid[ppid] = apid;
		}
	}

	np = of_find_compatible_node(NULL, NULL, "qcom,spmi-pmic-arb");
	if (!np)
		return;

	for_each_available_child_of_node(np, child) {
		u32 reg[2];
		struct spmi_device *sdev;

		if (of_property_read_u32_array(child, "reg", reg, 2))
			continue;
		if (reg[0] >= SM8150_AUDIT_MAX_SIDS)
			continue;
		sdev = spmi_find_device_by_of_node(child);
		if (sdev)
			ctx->sdevs[reg[0]] = sdev;
	}
	of_node_put(np);
}

static bool audit_gates_pass(const struct sm8150_audit_ctx *ctx,
			     const struct sm8150_audit_gate *gates,
			     size_t count, u32 *fail_pa, u32 *fail_val)
{
	size_t i;

	for (i = 0; i < count; i++) {
		void __iomem *base;
		u32 val;

		switch (gates[i].dom) {
		case SM8150_GATE_GCC:
			base = gates[i].ap_idx < ARRAY_SIZE(ctx->gcc_runs) ?
			       ctx->gcc_runs[gates[i].ap_idx] : NULL;
			break;
		case SM8150_GATE_GPUCC:
			base = gates[i].ap_idx < ARRAY_SIZE(ctx->gpucc_aps) ?
			       ctx->gpucc_aps[gates[i].ap_idx] : NULL;
			break;
		case SM8150_GATE_VIDEOCC:
			base = ctx->videocc;
			break;
		case SM8150_GATE_CAMCC:
			base = ctx->camcc;
			break;
		case SM8150_GATE_DISPCC:
			base = ctx->dispcc;
			break;
		default:
			base = NULL;
			break;
		}

		if (!base) {
			*fail_pa = gates[i].pa;
			*fail_val = 0;
			return false;
		}

		val = readl_relaxed(base + gates[i].offset);
		if ((val & gates[i].mask) != gates[i].expect) {
			*fail_pa = gates[i].pa;
			*fail_val = val;
			return false;
		}
	}

	*fail_pa = 0;
	*fail_val = 0;
	return true;
}

static struct device *audit_rpm_pin_owner(const char *owner_dev_name)
{
	struct device *dev;
	int rc;

	if (!owner_dev_name)
		return NULL;

	dev = bus_find_device_by_name(&platform_bus_type, NULL, owner_dev_name);
	if (!dev)
		return NULL;

	rc = pm_runtime_get_if_in_use(dev);
	if (rc <= 0) {
		put_device(dev);
		return NULL;
	}

	return dev;
}

static void audit_rpm_unpin_owner(struct device *dev)
{
	if (!dev)
		return;

	pm_runtime_put(dev);
	put_device(dev);
}

static void audit_capture_aoss(const struct sm8150_audit_ctx *ctx,
			       struct aoss_snapshot *out)
{
	u32 i;

	memset(out, 0, sizeof(*out));
	if (ctx->aoss_s15) {
		out->ptr_offset =
			readl_relaxed(ctx->aoss_s15 + SM8150_AUDIT_AOSS_PTR_OFF);
		out->cmddb_pa =
			readl_relaxed(ctx->aoss_s15 + SM8150_AUDIT_AOSS_CMDDB_PA_OFF);
		out->cmddb_size =
			readl_relaxed(ctx->aoss_s15 + SM8150_AUDIT_AOSS_CMDDB_SZ_OFF);
		out->magic =
			readl_relaxed(ctx->aoss_s15 + SM8150_AUDIT_AOSS_MAGIC_OFF);
		out->record_count =
			readl_relaxed(ctx->aoss_s15 + SM8150_AUDIT_AOSS_CNT_OFF);

		for (i = 0; i < SM8150_AUDIT_AOSS_REC_COUNT; i++) {
			void __iomem *rec = ctx->aoss_s15 +
					    SM8150_AUDIT_AOSS_REC_BASE +
					    i * SM8150_AUDIT_AOSS_REC_STRIDE;

			out->rec[i].stat_type = readl_relaxed(rec + 0x00);
			out->rec[i].count = readl_relaxed(rec + 0x04);
			out->rec[i].last_entered_at = audit_read_qword_io(rec + 0x08);
			out->rec[i].last_exited_at = audit_read_qword_io(rec + 0x10);
			out->rec[i].accumulated_duration =
				audit_read_qword_io(rec + 0x18);
		}
	}

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_subsystems); i++) {
		const struct smem_subsys_def *def = &sm8150_audit_subsystems[i];
		const struct aoss_sleep_rec *stat;

		stat = qcom_smem_get(def->pid, def->item, NULL);
		if (IS_ERR_OR_NULL(stat))
			continue;
		out->subsys_valid[i] = true;
		out->subsys[i] = *stat;
	}
}

static void audit_init_rsc_drv(struct sm8150_audit_ctx *ctx)
{
	struct device *dev;
	struct rsc_drv *drv = NULL;

	dev = bus_find_device_by_name(&platform_bus_type, NULL, "18200000.rsc");
	if (!dev)
		return;

	device_lock(dev);
	if (dev->driver)
		drv = dev_get_drvdata(dev);
	device_unlock(dev);

	if (!drv) {
		put_device(dev);
		return;
	}

	ctx->rsc_dev = dev;
	ctx->rsc_drv = drv;
}

static void audit_put_rsc_drv(struct sm8150_audit_ctx *ctx)
{
	if (ctx->rsc_dev) {
		put_device(ctx->rsc_dev);
		ctx->rsc_dev = NULL;
		ctx->rsc_drv = NULL;
	}
}

static void audit_capture_rsc(const struct sm8150_audit_ctx *ctx,
			      struct rsc_snapshot *out)
{
	u32 t, c;

	memset(out, 0, sizeof(*out));
	if (ctx->rsc_glob) {
		out->glob_drv_id =
			readl_relaxed(ctx->rsc_glob + SM8150_AUDIT_RSC_DRV_ID_OFF);
		out->glob_solver_cfg =
			readl_relaxed(ctx->rsc_glob + SM8150_AUDIT_RSC_SOLVER_CFG_OFF);
		out->glob_prnt_chld =
			readl_relaxed(ctx->rsc_glob + SM8150_AUDIT_RSC_PRNT_CHLD_OFF);
	}

	if (!ctx->rsc_drv2)
		return;

	out->drv2_id = readl_relaxed(ctx->rsc_drv2 + SM8150_AUDIT_RSC_DRV_ID_OFF);
	out->ctl_tcs_hi = readl_relaxed(ctx->rsc_drv2 + SM8150_AUDIT_RSC_CTL_HI_OFF);
	out->ctl_tcs_lo = readl_relaxed(ctx->rsc_drv2 + SM8150_AUDIT_RSC_CTL_LO_OFF);
	out->irq_enable = readl_relaxed(ctx->rsc_drv2 + SM8150_AUDIT_RSC_IRQ_EN_OFF);
	out->irq_status = readl_relaxed(ctx->rsc_drv2 + SM8150_AUDIT_RSC_IRQ_STS_OFF);
	out->wait_cmpl = readl_relaxed(ctx->rsc_drv2 + SM8150_AUDIT_RSC_WAIT_CMPL_OFF);

	for (t = 0; t < SM8150_AUDIT_RSC_NUM_TCS; t++) {
		u32 tcs_off = SM8150_AUDIT_RSC_TCS_BASE +
			      t * SM8150_AUDIT_RSC_TCS_STRIDE;
		struct rsc_tcs_snap *ts = &out->tcs[t];

		ts->control = readl_relaxed(ctx->rsc_drv2 + tcs_off +
					    SM8150_AUDIT_RSC_TCS_CTRL_OFF);
		ts->status = readl_relaxed(ctx->rsc_drv2 + tcs_off +
					   SM8150_AUDIT_RSC_TCS_STS_OFF);
		ts->cmd_enable = readl_relaxed(ctx->rsc_drv2 + tcs_off +
					       SM8150_AUDIT_RSC_TCS_CMD_EN_OFF);

		for (c = 0; c < SM8150_AUDIT_RSC_NUM_CMDS; c++) {
			u32 cmd_off;

			if (!(ts->cmd_enable & BIT(c)))
				continue;
			cmd_off = tcs_off + c * SM8150_AUDIT_RSC_CMD_STRIDE;
			ts->cmd[c].msgid =
				readl_relaxed(ctx->rsc_drv2 + cmd_off +
					      SM8150_AUDIT_RSC_CMD_MSGID_OFF);
			ts->cmd[c].addr =
				readl_relaxed(ctx->rsc_drv2 + cmd_off +
					      SM8150_AUDIT_RSC_CMD_ADDR_OFF);
			ts->cmd[c].data =
				readl_relaxed(ctx->rsc_drv2 + cmd_off +
					      SM8150_AUDIT_RSC_CMD_DATA_OFF);
			ts->cmd[c].status =
				readl_relaxed(ctx->rsc_drv2 + cmd_off +
					      SM8150_AUDIT_RSC_CMD_STS_OFF);
			ts->cmd[c].resp_data =
				readl_relaxed(ctx->rsc_drv2 + cmd_off +
					      SM8150_AUDIT_RSC_CMD_RESP_OFF);
		}
	}

	if (ctx->rsc_drv) {
		struct rpmh_ctrlr *ctrlr = &ctx->rsc_drv->client;
		unsigned long flags;

		if (spin_trylock_irqsave(&ctrlr->cache_lock, flags)) {
			struct cache_req *req;

			out->cache_valid = true;
			out->cache_dirty = ctrlr->dirty;
			list_for_each_entry(req, &ctrlr->cache, list) {
				u32 idx = out->cache_req_count;

				if (idx >= SM8150_AUDIT_RSC_MAX_CACHE_REQS) {
					out->cache_truncated = true;
					break;
				}
				out->cache_reqs[idx].addr = req->addr;
				out->cache_reqs[idx].sleep_val = req->sleep_val;
				out->cache_reqs[idx].wake_val = req->wake_val;
				out->cache_req_count = idx + 1;
			}
			spin_unlock_irqrestore(&ctrlr->cache_lock, flags);
		}
	}
}

static bool audit_spmi_obsrvr_allowed(const struct sm8150_audit_ctx *ctx,
				      u16 apid, u32 *obsrvr_cfg_out)
{
	u32 base_off, sts;

	*obsrvr_cfg_out = 0;
	if (!ctx->spmi_obsrvr ||
	    ctx->spmi_hw_ver < SM8150_AUDIT_SPMI_VER_V5_MIN)
		return false;
	if (apid >= ctx->spmi_num_apids)
		return false;

	base_off = apid * SM8150_AUDIT_SPMI_OBSRVR_STRIDE;
	if (base_off + SM8150_AUDIT_SPMI_OBSRVR_STS + 4U >
	    SM8150_AUDIT_SPMI_OBSRVR_SIZE)
		return false;

	/*
	 * On PMIC Arbiter v5, observer +0x04 (PMIC_ARB_CONFIG) holds channel
	 * IRQ/priority config (0 on polled channels), not a read-enable bit.
	 * Mapped APIDs are readable on EE0 obsrvr unless +0x08 latches DENIED.
	 */
	*obsrvr_cfg_out = readl_relaxed(ctx->spmi_obsrvr + base_off +
					SM8150_AUDIT_SPMI_OBSRVR_CFG_OFF);
	sts = readl_relaxed(ctx->spmi_obsrvr + base_off +
			    SM8150_AUDIT_SPMI_OBSRVR_STS);
	return !(sts & SM8150_AUDIT_SPMI_STS_DENIED);
}

static void audit_capture_spmi_reg(struct sm8150_audit_ctx *ctx, size_t idx,
				   struct spmi_reg_snap *out)
{
	const struct sm8150_audit_spmi_reg *def = &sm8150_audit_spmi_regs[idx];
	struct spmi_device *sdev;
	u16 apid;
	u8 buf[4];
	int rc;

	memset(out, 0, sizeof(*out));
	if (def->ppid >= SM8150_AUDIT_MAX_PPID) {
		out->status = SPMI_ST_UNMAPPED;
		return;
	}
	apid = ctx->ppid_to_apid[def->ppid];
	out->apid = apid;
	if (apid == SM8150_AUDIT_INVALID_APID) {
		out->status = SPMI_ST_UNMAPPED;
		return;
	}
	if (ctx->spmi_reg_denied[idx] ||
	    !audit_spmi_obsrvr_allowed(ctx, apid, &out->obsrvr_cfg)) {
		ctx->spmi_reg_denied[idx] = true;
		out->status = SPMI_ST_DENIED;
		out->rc = -EPERM;
		return;
	}
	if (def->sid >= SM8150_AUDIT_MAX_SIDS || !ctx->sdevs[def->sid]) {
		out->status = SPMI_ST_NO_DEV;
		return;
	}

	sdev = ctx->sdevs[def->sid];
	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_TYPE,
				     buf, 2);
	if (rc)
		goto err_read;
	out->type = buf[0];
	out->subtype = buf[1];

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_STATUS1,
				     &out->status1, 1);
	if (rc)
		goto err_read;

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_VSET_LB,
				     buf, 4);
	if (rc)
		goto err_read;
	out->vset_lb = buf[0];
	out->vset_ub = buf[1];
	out->vset_valid_lb = buf[2];
	out->vset_valid_ub = buf[3];

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_MODE_CTL,
				     buf, 2);
	if (rc)
		goto err_read;
	out->mode_ctl = buf[0];
	out->en_ctl = buf[1];

	rc = spmi_ext_register_readl(sdev, def->base + def->tail_off,
				     &out->tail_val, 1);
	if (rc)
		goto err_read;

	out->status = SPMI_ST_OK;
	return;

err_read:
	if (rc == -ENODEV) {
		out->status = SPMI_ST_UNMAPPED;
	} else if (rc == -EPERM || rc == -EACCES) {
		ctx->spmi_reg_denied[idx] = true;
		out->status = SPMI_ST_DENIED;
	} else {
		out->status = SPMI_ST_ERR;
	}
	out->rc = rc;
}

static void audit_capture_spmi_clk(struct sm8150_audit_ctx *ctx, size_t idx,
				   struct spmi_clk_snap *out)
{
	const struct sm8150_audit_spmi_clk *def = &sm8150_audit_spmi_clks[idx];
	struct spmi_device *sdev;
	u16 apid;
	u8 buf[2];
	int rc;

	memset(out, 0, sizeof(*out));
	if (def->ppid >= SM8150_AUDIT_MAX_PPID) {
		out->status = SPMI_ST_UNMAPPED;
		return;
	}
	apid = ctx->ppid_to_apid[def->ppid];
	out->apid = apid;
	if (apid == SM8150_AUDIT_INVALID_APID) {
		out->status = SPMI_ST_UNMAPPED;
		return;
	}
	if (ctx->spmi_clk_denied[idx] ||
	    !audit_spmi_obsrvr_allowed(ctx, apid, &out->obsrvr_cfg)) {
		ctx->spmi_clk_denied[idx] = true;
		out->status = SPMI_ST_DENIED;
		out->rc = -EPERM;
		return;
	}
	if (def->sid >= SM8150_AUDIT_MAX_SIDS || !ctx->sdevs[def->sid]) {
		out->status = SPMI_ST_NO_DEV;
		return;
	}

	sdev = ctx->sdevs[def->sid];
	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_TYPE,
				     buf, 2);
	if (rc)
		goto err_read;
	out->type = buf[0];
	out->subtype = buf[1];

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_STATUS1,
				     &out->status1, 1);
	if (rc)
		goto err_read;

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_CLK_DIV_CTL1,
				     buf, 2);
	if (rc)
		goto err_read;
	out->div_ctl1 = buf[0];
	out->pc_ctl = buf[1];

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_EN_CTL,
				     &out->en_ctl, 1);
	if (rc)
		goto err_read;

	rc = spmi_ext_register_readl(sdev,
				     def->base + SM8150_AUDIT_SPMI_REG_PD_CTL,
				     &out->pd_ctl, 1);
	if (rc)
		goto err_read;

	out->status = SPMI_ST_OK;
	return;

err_read:
	if (rc == -ENODEV) {
		out->status = SPMI_ST_UNMAPPED;
	} else if (rc == -EPERM || rc == -EACCES) {
		ctx->spmi_clk_denied[idx] = true;
		out->status = SPMI_ST_DENIED;
	} else {
		out->status = SPMI_ST_ERR;
	}
	out->rc = rc;
}

static void audit_capture_plane2(const struct sm8150_audit_ctx *ctx,
				 struct hw_audit_snapshot *snap)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_gcc_regs); i++) {
		const struct sm8150_audit_cc_reg *r = &sm8150_audit_gcc_regs[i];
		void __iomem *base = ctx->gcc_runs[r->ap_idx];

		snap->gcc_vals[i] = base ? readl_relaxed(base + r->offset) : 0;
	}

	if (audit_gates_pass(ctx, sm8150_audit_gpucc_gates,
			     ARRAY_SIZE(sm8150_audit_gpucc_gates),
			     &snap->gpucc_hdr.fail_gate_pa,
			     &snap->gpucc_hdr.fail_gate_val)) {
		snap->gpucc_hdr.gated_off = false;
		for (i = 0; i < ARRAY_SIZE(sm8150_audit_gpucc_regs); i++) {
			const struct sm8150_audit_cc_reg *r =
				&sm8150_audit_gpucc_regs[i];
			void __iomem *base = ctx->gpucc_aps[r->ap_idx];

			snap->gpucc_vals[i] =
				base ? readl_relaxed(base + r->offset) : 0;
		}
	} else {
		snap->gpucc_hdr.gated_off = true;
	}

	if (ctx->videocc &&
	    audit_gates_pass(ctx, sm8150_audit_videocc_gates,
			     ARRAY_SIZE(sm8150_audit_videocc_gates),
			     &snap->videocc_hdr.fail_gate_pa,
			     &snap->videocc_hdr.fail_gate_val)) {
		snap->videocc_hdr.gated_off = false;
		for (i = 0; i < ARRAY_SIZE(sm8150_audit_videocc_regs); i++)
			snap->videocc_vals[i] =
				readl_relaxed(ctx->videocc +
					      sm8150_audit_videocc_regs[i].offset);
	} else {
		snap->videocc_hdr.gated_off = true;
	}

	if (ctx->camcc &&
	    audit_gates_pass(ctx, sm8150_audit_camcc_gates,
			     ARRAY_SIZE(sm8150_audit_camcc_gates),
			     &snap->camcc_hdr.fail_gate_pa,
			     &snap->camcc_hdr.fail_gate_val)) {
		snap->camcc_hdr.gated_off = false;
		for (i = 0; i < ARRAY_SIZE(sm8150_audit_camcc_regs); i++)
			snap->camcc_vals[i] =
				readl_relaxed(ctx->camcc +
					      sm8150_audit_camcc_regs[i].offset);
	} else {
		snap->camcc_hdr.gated_off = true;
	}

	if (ctx->dispcc &&
	    audit_gates_pass(ctx, sm8150_audit_dispcc_gates,
			     ARRAY_SIZE(sm8150_audit_dispcc_gates),
			     &snap->dispcc_hdr.fail_gate_pa,
			     &snap->dispcc_hdr.fail_gate_val)) {
		snap->dispcc_hdr.gated_off = false;
		for (i = 0; i < ARRAY_SIZE(sm8150_audit_dispcc_regs); i++)
			snap->dispcc_vals[i] =
				readl_relaxed(ctx->dispcc +
					      sm8150_audit_dispcc_regs[i].offset);
	} else {
		snap->dispcc_hdr.gated_off = true;
	}

	if (ctx->refgen) {
		snap->refgen_bias_en =
			readl_relaxed(ctx->refgen + SM8150_AUDIT_REFGEN_BIAS_EN_OFF);
		snap->refgen_bg_ctrl =
			readl_relaxed(ctx->refgen + SM8150_AUDIT_REFGEN_BG_CTRL_OFF);
	}
}

static void audit_capture_plane3(const struct sm8150_audit_ctx *ctx,
				 struct hw_audit_snapshot *snap,
				 bool atomic_ctx)
{
	u32 i;

	if (ctx->apps_smmu_gr && ctx->apps_smmu_cb) {
		struct apps_smmu_snap *sm = &snap->apps_smmu;

		sm->scr0 = readl_relaxed(ctx->apps_smmu_gr + SM8150_AUDIT_SMMU_SCR0_OFF);
		sm->idr0 = readl_relaxed(ctx->apps_smmu_gr + SM8150_AUDIT_SMMU_IDR0_OFF);
		sm->idr1 = readl_relaxed(ctx->apps_smmu_gr + SM8150_AUDIT_SMMU_IDR1_OFF);
		sm->sgfsr = readl_relaxed(ctx->apps_smmu_gr + SM8150_AUDIT_SMMU_SGFSR_OFF);
		sm->sgfsynr0 =
			readl_relaxed(ctx->apps_smmu_gr + SM8150_AUDIT_SMMU_SGFSYNR0_OFF);
		sm->sgfsynr1 =
			readl_relaxed(ctx->apps_smmu_gr + SM8150_AUDIT_SMMU_SGFSYNR1_OFF);
		sm->num_smrg = min_t(u32, sm->idr0 & 0xffU,
				     SM8150_AUDIT_APPS_SMMU_MAX_SMR);
		sm->num_cb = min_t(u32, sm->idr1 & 0xffU,
				   SM8150_AUDIT_APPS_SMMU_MAX_CB);

		for (i = 0; i < sm->num_smrg; i++) {
			u32 smr, s2cr, type, cbndx;

			smr = readl_relaxed(ctx->apps_smmu_gr +
					    SM8150_AUDIT_SMMU_SMR_BASE + 4U * i);
			s2cr = readl_relaxed(ctx->apps_smmu_gr +
					     SM8150_AUDIT_SMMU_S2CR_BASE + 4U * i);
			sm->smr[i] = smr;
			sm->s2cr[i] = s2cr;

			if (!(smr & BIT(31)))
				continue;
			type = (s2cr >> 16) & 0x3U;
			cbndx = s2cr & 0xffU;
			if (type == 0U && cbndx < sm->num_cb)
				sm->cb[cbndx].valid = true;
		}

		for (i = 0; i < sm->num_cb; i++) {
			void __iomem *cb_base;

			if (!sm->cb[i].valid)
				continue;
			cb_base = ctx->apps_smmu_cb +
				  i * SM8150_AUDIT_SMMU_CB_STRIDE;
			sm->cb[i].sctlr =
				readl_relaxed(cb_base + SM8150_AUDIT_SMMU_CB_SCTLR_OFF);
			sm->cb[i].fsr =
				readl_relaxed(cb_base + SM8150_AUDIT_SMMU_CB_FSR_OFF);
			sm->cb[i].fsynr0 =
				readl_relaxed(cb_base + SM8150_AUDIT_SMMU_CB_FSYNR0_OFF);
		}
	}

	if (!ctx->adreno_cb) {
		snap->adreno_smmu.gated_off = true;
		snap->adreno_smmu.gate_reason = AUDIT_GATE_UNMAPPED;
	} else if (atomic_ctx) {
		snap->adreno_smmu.gated_off = true;
		snap->adreno_smmu.gate_reason = AUDIT_GATE_ATOMIC_CTX;
	} else {
		struct device *owner =
			audit_rpm_pin_owner(SM8150_AUDIT_ADRENO_SMMU_OWNER);

		if (!owner) {
			snap->adreno_smmu.gated_off = true;
			snap->adreno_smmu.gate_reason = AUDIT_GATE_RPM_INACTIVE;
		} else if (!audit_gates_pass(ctx,
					     sm8150_audit_adreno_smmu_gates,
					     ARRAY_SIZE(sm8150_audit_adreno_smmu_gates),
					     &snap->adreno_smmu.fail_gate_pa,
					     &snap->adreno_smmu.fail_gate_val)) {
			snap->adreno_smmu.gated_off = true;
			snap->adreno_smmu.gate_reason = AUDIT_GATE_MMIO_FAIL;
			audit_rpm_unpin_owner(owner);
		} else {
			snap->adreno_smmu.gated_off = false;
			for (i = 0; i < SM8150_AUDIT_ADRENO_NUM_CB; i++) {
				void __iomem *cb_base =
					ctx->adreno_cb +
					i * SM8150_AUDIT_SMMU_CB_STRIDE;

				snap->adreno_smmu.cb[i].valid = true;
				snap->adreno_smmu.cb[i].sctlr =
					readl_relaxed(cb_base +
						      SM8150_AUDIT_SMMU_CB_SCTLR_OFF);
				snap->adreno_smmu.cb[i].fsr =
					readl_relaxed(cb_base +
						      SM8150_AUDIT_SMMU_CB_FSR_OFF);
				snap->adreno_smmu.cb[i].fsynr0 =
					readl_relaxed(cb_base +
						      SM8150_AUDIT_SMMU_CB_FSYNR0_OFF);
			}
			audit_rpm_unpin_owner(owner);
		}
	}

	if (ctx->llcc_trp && ctx->llcc_cmn) {
		snap->llcc.hw_info =
			readl_relaxed(ctx->llcc_cmn + SM8150_AUDIT_LLCC_HW_INFO_OFF);
		snap->llcc.common_status0 =
			readl_relaxed(ctx->llcc_cmn + SM8150_AUDIT_LLCC_CMN_STS0_OFF);
		snap->llcc.dis_cap_alloc =
			readl_relaxed(ctx->llcc_trp + SM8150_AUDIT_LLCC_DIS_CAP_OFF);
		snap->llcc.pcb_act =
			readl_relaxed(ctx->llcc_trp + SM8150_AUDIT_LLCC_PCB_ACT_OFF);

		for (i = 0; i < SM8150_AUDIT_LLCC_NUM_SLICES; i++) {
			snap->llcc.slice[i].status =
				readl_relaxed(ctx->llcc_trp +
					      SM8150_AUDIT_LLCC_TRP_STS_OFF(i));
			snap->llcc.slice[i].attr0 =
				readl_relaxed(ctx->llcc_trp +
					      SM8150_AUDIT_LLCC_TRP_ATTR0_OFF(i));
			snap->llcc.slice[i].attr1 =
				readl_relaxed(ctx->llcc_trp +
					      SM8150_AUDIT_LLCC_TRP_ATTR1_OFF(i));
		}
	}

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_epss_domains); i++) {
		void __iomem *base = ctx->epss[i];

		if (!base)
			continue;
		snap->epss[i].enable = readl_relaxed(base + SM8150_AUDIT_EPSS_EN_OFF);
		snap->epss[i].dcvs_ctrl = readl_relaxed(base + SM8150_AUDIT_EPSS_DCVS_OFF);
		snap->epss[i].current_vote =
			readl_relaxed(base + SM8150_AUDIT_EPSS_VOTE_OFF);
		snap->epss[i].perf_state =
			readl_relaxed(base + SM8150_AUDIT_EPSS_PERF_OFF);
	}

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_noc_ports); i++) {
		const struct sm8150_audit_noc_port *p = &sm8150_audit_noc_ports[i];
		struct noc_port_snap *ns = &snap->noc[i];
		bool dynamic = p->owner_dev_name || p->gate_count > 0 ||
			       p->requires_bcm || p->requires_dynamic_pm;
		struct device *owner = NULL;
		void __iomem *base;

		if (!ctx->noc_pages[p->page_idx]) {
			ns->gated_off = true;
			ns->gate_reason = AUDIT_GATE_UNMAPPED;
			continue;
		}

		if (dynamic) {
			if (atomic_ctx) {
				ns->gated_off = true;
				ns->gate_reason = AUDIT_GATE_ATOMIC_CTX;
				continue;
			}
			if (p->requires_dynamic_pm || !p->owner_dev_name) {
				ns->gated_off = true;
				ns->gate_reason = AUDIT_GATE_DYNAMIC_PM;
				continue;
			}
			owner = audit_rpm_pin_owner(p->owner_dev_name);
			if (!owner) {
				ns->gated_off = true;
				ns->gate_reason = AUDIT_GATE_RPM_INACTIVE;
				continue;
			}
			if (p->gate_count &&
			    !audit_gates_pass(ctx,
					      &sm8150_audit_noc_gates[p->gate_start],
					      p->gate_count,
					      &ns->fail_gate_pa,
					      &ns->fail_gate_val)) {
				ns->gated_off = true;
				ns->gate_reason = AUDIT_GATE_MMIO_FAIL;
				audit_rpm_unpin_owner(owner);
				continue;
			}
		}

		ns->gated_off = false;
		base = ctx->noc_pages[p->page_idx] + p->page_off;
		ns->coreid = readl_relaxed(base + SM8150_AUDIT_NOC_COREID_OFF);
		ns->revid = readl_relaxed(base + SM8150_AUDIT_NOC_REVID_OFF);
		ns->mainctl_lo = readl_relaxed(base + SM8150_AUDIT_NOC_MAINCTL_LO_OFF);
		ns->mainctl_hi = readl_relaxed(base + SM8150_AUDIT_NOC_MAINCTL_HI_OFF);
		ns->limitbw_lo = readl_relaxed(base + SM8150_AUDIT_NOC_LIMITBW_LO_OFF);
		ns->shaping_lo = readl_relaxed(base + SM8150_AUDIT_NOC_SHAPING_LO_OFF);
		audit_rpm_unpin_owner(owner);
	}
}

static void audit_capture_plane4(const struct sm8150_audit_ctx *ctx,
				 struct hw_audit_snapshot *snap)
{
	u32 i;

	if (ctx->pdc_apps) {
		snap->pdc.version =
			readl_relaxed(ctx->pdc_apps + SM8150_AUDIT_PDC_VER_OFF);
		snap->pdc.irq_param =
			readl_relaxed(ctx->pdc_apps + SM8150_AUDIT_PDC_PARAM_OFF);
		for (i = 0; i < SM8150_AUDIT_PDC_IRQ_EN_BANKS; i++)
			snap->pdc.irq_enable[i] =
				readl_relaxed(ctx->pdc_apps +
					      SM8150_AUDIT_PDC_IRQ_EN_BASE + 4U * i);
		for (i = 0; i < SM8150_AUDIT_PDC_NUM_PINS; i++)
			snap->pdc.irq_cfg[i] =
				readl_relaxed(ctx->pdc_apps +
					      SM8150_AUDIT_PDC_IRQ_CFG_BASE + 4U * i);
	}

	if (ctx->gicd) {
		snap->gicd.ctlr =
			readl_relaxed(ctx->gicd + SM8150_AUDIT_GICD_CTLR_OFF);
		snap->gicd.typer =
			readl_relaxed(ctx->gicd + SM8150_AUDIT_GICD_TYPER_OFF);
		for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++) {
			snap->gicd.isenabler[i] =
				readl_relaxed(ctx->gicd +
					      SM8150_AUDIT_GICD_ISENABLER_BASE + 4U * i);
			snap->gicd.ispendr[i] =
				readl_relaxed(ctx->gicd +
					      SM8150_AUDIT_GICD_ISPENDR_BASE + 4U * i);
			snap->gicd.isactiver[i] =
				readl_relaxed(ctx->gicd +
					      SM8150_AUDIT_GICD_ISACTIVER_BASE + 4U * i);
		}
	}

	if (ctx->gicr) {
		for (i = 0; i < SM8150_AUDIT_GICR_NUM_CPUS; i++) {
			void __iomem *rbase = ctx->gicr +
					      i * SM8150_AUDIT_GICR_CPU_STRIDE;

			snap->gicr[i].waker =
				readl_relaxed(rbase + SM8150_AUDIT_GICR_WAKER_OFF);
			snap->gicr[i].isenabler0 =
				readl_relaxed(rbase + SM8150_AUDIT_GICR_ISENABLER0_OFF);
			snap->gicr[i].ispendr0 =
				readl_relaxed(rbase + SM8150_AUDIT_GICR_ISPENDR0_OFF);
			snap->gicr[i].isactiver0 =
				readl_relaxed(rbase + SM8150_AUDIT_GICR_ISACTIVER0_OFF);
		}
	}
}

static void audit_capture_full(struct sm8150_audit_ctx *ctx,
			       struct hw_audit_snapshot *snap,
			       const char *point, bool atomic_ctx)
{
	size_t i;

	memset(snap, 0, sizeof(*snap));
	snap->capture_point = point;
	snap->arch_timer_cnt = arch_timer_read_counter();
	if (!atomic_ctx) {
		snap->boottime_ns = ktime_get_boottime_ns();
		audit_load_cmddb(ctx);
	}

	audit_capture_aoss(ctx, &snap->aoss);
	if (ctx->pdc_global) {
		snap->pdc_glob_active =
			readl_relaxed(ctx->pdc_global +
				      SM8150_AUDIT_PDC_GLOB_ACTIVE_OFF);
		snap->pdc_glob_qdss =
			readl_relaxed(ctx->pdc_global +
				      SM8150_AUDIT_PDC_GLOB_QDSS_OFF);
	}
	audit_capture_rsc(ctx, &snap->rsc);

	snap->spmi_hw_ver = ctx->spmi_hw_ver;
	snap->spmi_num_apids = ctx->spmi_num_apids;
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_spmi_regs); i++)
		audit_capture_spmi_reg(ctx, i, &snap->spmi_regs[i]);
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_spmi_clks); i++)
		audit_capture_spmi_clk(ctx, i, &snap->spmi_clks[i]);

	audit_capture_plane2(ctx, snap);
	audit_capture_plane3(ctx, snap, atomic_ctx);
	audit_capture_plane4(ctx, snap);
	snap->valid = true;
}

static void audit_capture_gic_pending(const struct sm8150_audit_ctx *ctx,
				      u32 gicd_ispendr[SM8150_AUDIT_GICD_NUM_BANKS],
				      u32 gicr_ispendr0[SM8150_AUDIT_GICR_NUM_CPUS])
{
	u32 i;

	memset(gicd_ispendr, 0, sizeof(u32) * SM8150_AUDIT_GICD_NUM_BANKS);
	memset(gicr_ispendr0, 0, sizeof(u32) * SM8150_AUDIT_GICR_NUM_CPUS);

	if (ctx->gicd) {
		for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++)
			gicd_ispendr[i] =
				readl_relaxed(ctx->gicd +
					      SM8150_AUDIT_GICD_ISPENDR_BASE + 4U * i);
	}

	if (ctx->gicr) {
		for (i = 0; i < SM8150_AUDIT_GICR_NUM_CPUS; i++)
			gicr_ispendr0[i] =
				readl_relaxed(ctx->gicr +
					      i * SM8150_AUDIT_GICR_CPU_STRIDE +
					      SM8150_AUDIT_GICR_ISPENDR0_OFF);
	}
}

static void audit_record_wake_irq(struct sm8150_audit_ctx *ctx, unsigned int irq)
{
	u32 i;

	if (!irq)
		return;
	for (i = 0; i < ctx->wake_irq_count; i++) {
		if (ctx->wake_irqs[i].irq == irq) {
			ctx->wake_irqs[i].hits++;
			return;
		}
	}
	if (ctx->wake_irq_count < SM8150_AUDIT_MAX_WAKE_IRQS) {
		ctx->wake_irqs[ctx->wake_irq_count].irq = irq;
		ctx->wake_irqs[ctx->wake_irq_count].hits = 1;
		ctx->wake_irq_count++;
	}
}

static void audit_suspend_hook(struct sm8150_audit_ctx *ctx, const char *point)
{
	bool do_s2idle, do_unplugged;
	unsigned long flags;

	do_s2idle = READ_ONCE(ctx->s2idle_armed);
	/* Pairs with smp_store_release() publishing UNPLUGGED_ACTIVE */
	do_unplugged = (smp_load_acquire(&ctx->unplugged_state) == UNPLUGGED_ACTIVE);
	if (!do_s2idle && !do_unplugged)
		return;

	local_irq_save(flags);
	if (do_unplugged) {
		ctx->unplugged_entries++;
		ctx->unplugged_need_resume = true;
	}

	if (do_s2idle) {
		audit_capture_full(ctx, &ctx->s2idle_snap, point, true);
		ctx->s2idle_need_resume = true;
		WRITE_ONCE(ctx->s2idle_armed, false);
		if (do_unplugged && !ctx->unplugged_first_snap.valid)
			ctx->unplugged_first_snap = ctx->s2idle_snap;
	} else if (do_unplugged && !ctx->unplugged_first_snap.valid) {
		audit_capture_full(ctx, &ctx->unplugged_first_snap, point, true);
	}
	local_irq_restore(flags);
}

static void audit_resume_hook(struct sm8150_audit_ctx *ctx)
{
	bool do_s2idle = ctx->s2idle_need_resume;
	bool do_unplugged = ctx->unplugged_need_resume;
	u32 gicd_pend[SM8150_AUDIT_GICD_NUM_BANKS];
	u32 gicr_pend[SM8150_AUDIT_GICR_NUM_CPUS];
	unsigned int wake_irq;
	unsigned long flags;
	u32 i, bit;

	if (!do_s2idle && !do_unplugged)
		return;

	local_irq_save(flags);
	audit_capture_gic_pending(ctx, gicd_pend, gicr_pend);
	wake_irq = pm_wakeup_irq();

	if (do_s2idle) {
		ctx->s2idle_need_resume = false;
		ctx->s2idle_post.arch_timer_cnt = arch_timer_read_counter();
		ctx->s2idle_post.wakeup_irq = wake_irq;
		audit_capture_aoss(ctx, &ctx->s2idle_post.aoss);
		audit_capture_rsc(ctx, &ctx->s2idle_post.rsc);
		memcpy(ctx->s2idle_post.gicd_ispendr, gicd_pend, sizeof(gicd_pend));
		memcpy(ctx->s2idle_post.gicr_ispendr0, gicr_pend, sizeof(gicr_pend));
		ctx->s2idle_post.valid = true;
	}

	if (do_unplugged) {
		ctx->unplugged_need_resume = false;
		/* Pairs with smp_store_release() in work/open paths */
		if (smp_load_acquire(&ctx->unplugged_state) == UNPLUGGED_ACTIVE) {
			ctx->unplugged_resumes++;
			if (!ctx->unplugged_post_rsc_valid) {
				audit_capture_rsc(ctx, &ctx->unplugged_post_rsc);
				ctx->unplugged_post_rsc_valid = true;
			}
			audit_record_wake_irq(ctx, wake_irq);
			for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++) {
				u32 mask = gicd_pend[i];

				ctx->wake_gicd_or[i] |= mask;
				while (mask) {
					u32 intid;

					bit = __ffs(mask);
					mask &= ~BIT(bit);
					intid = i * 32U + bit;
					if (intid < SM8150_AUDIT_MAX_SPI)
						ctx->wake_spi_hits[intid]++;
				}
			}
			for (i = 0; i < SM8150_AUDIT_GICR_NUM_CPUS; i++) {
				u32 mask = gicr_pend[i];

				while (mask) {
					bit = __ffs(mask);
					mask &= ~BIT(bit);
					ctx->wake_gicr_hits[i][bit]++;
				}
			}
		}
	}
	local_irq_restore(flags);
}

static int audit_syscore_suspend(void *data)
{
	struct sm8150_audit_ctx *ctx = data;

	audit_suspend_hook(ctx, "syscore_suspend");
	return 0;
}

static void audit_syscore_resume(void *data)
{
	struct sm8150_audit_ctx *ctx = data;

	audit_resume_hook(ctx);
}

static const struct syscore_ops audit_syscore_ops = {
	.suspend = audit_syscore_suspend,
	.resume = audit_syscore_resume,
};

#ifdef CONFIG_SUSPEND
static int audit_s2idle_prepare_late(void)
{
	if (audit_ctx)
		audit_suspend_hook(audit_ctx, "s2idle_prepare_late");
	return 0;
}

static void audit_s2idle_restore_early(void)
{
	if (audit_ctx)
		audit_resume_hook(audit_ctx);
}

static const struct platform_s2idle_ops audit_s2idle_ops = {
	.prepare_late = audit_s2idle_prepare_late,
	.restore_early = audit_s2idle_restore_early,
};
#endif

static void audit_capture_battery(struct battery_snap *out)
{
	struct power_supply *psy;
	union power_supply_propval val;

	memset(out, 0, sizeof(*out));
	psy = power_supply_get_by_name("battery");
	if (psy) {
		out->valid = true;
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CHARGE_COUNTER,
					       &val)) {
			out->charge_counter_valid = true;
			out->charge_counter_uah = val.intval;
		}
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					       &val)) {
			out->voltage_valid = true;
			out->voltage_uv = val.intval;
		}
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW,
					       &val)) {
			out->current_valid = true;
			out->current_ua = val.intval;
		}
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY,
					       &val)) {
			out->capacity_valid = true;
			out->capacity = val.intval;
		}
		if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS,
					       &val)) {
			out->status_valid = true;
			out->status = val.intval;
		}
		power_supply_put(psy);
	}

	if (!out->charge_counter_valid) {
		psy = power_supply_get_by_name("bms");
		if (psy) {
			if (!power_supply_get_property(psy,
						       POWER_SUPPLY_PROP_CHARGE_COUNTER,
						       &val)) {
				out->valid = true;
				out->charge_counter_valid = true;
				out->charge_counter_uah = val.intval;
			}
			power_supply_put(psy);
		}
	}
}

static void audit_capture_wakeup_sources(struct ws_entry_snap *arr, u32 *cnt_out)
{
	struct wakeup_source *ws;
	u32 cnt = 0;
	int srcu_idx;

	srcu_idx = wakeup_sources_read_lock();
	for_each_wakeup_source(ws) {
		unsigned long flags;
		ktime_t total_time, prevent_time;
		struct ws_entry_snap *e;

		if (cnt >= SM8150_AUDIT_MAX_WS_SNAP)
			break;
		e = &arr[cnt];
		spin_lock_irqsave(&ws->lock, flags);
		strscpy(e->name, ws->name ? ws->name : "unknown", sizeof(e->name));
		e->active_count = ws->active_count;
		e->event_count = ws->event_count;
		e->wakeup_count = ws->wakeup_count;
		e->expire_count = ws->expire_count;
		e->active = ws->active;
		total_time = ws->total_time;
		prevent_time = ws->prevent_sleep_time;
		if (ws->active) {
			ktime_t now = ktime_get();

			total_time = ktime_add(total_time,
					       ktime_sub(now, ws->last_time));
			if (ws->autosleep_enabled)
				prevent_time =
					ktime_add(prevent_time,
						  ktime_sub(now,
							    ws->start_prevent_time));
		}
		spin_unlock_irqrestore(&ws->lock, flags);

		e->total_time_ms = ktime_to_ms(total_time);
		e->prevent_sleep_time_ms = ktime_to_ms(prevent_time);
		cnt++;
	}
	wakeup_sources_read_unlock(srcu_idx);
	*cnt_out = cnt;
}

static void audit_capture_unplugged_baseline(const struct sm8150_audit_ctx *ctx,
					     struct unplugged_baseline *out)
{
	u32 i;

	memset(out, 0, sizeof(*out));
	out->boottime_ns = ktime_get_boottime_ns();
	out->arch_timer_cnt = arch_timer_read_counter();
	audit_capture_aoss(ctx, &out->aoss);

	out->sstats.success = suspend_stats.success;
	out->sstats.fail = suspend_stats.fail;
	out->sstats.last_hw_sleep = suspend_stats.last_hw_sleep;
	out->sstats.total_hw_sleep = suspend_stats.total_hw_sleep;
	out->sstats.max_hw_sleep = suspend_stats.max_hw_sleep;
	for (i = 0; i < SUSPEND_NR_STEPS; i++)
		out->sstats.step_failures[i] = suspend_stats.step_failures[i];

	audit_capture_battery(&out->batt);
	audit_capture_wakeup_sources(out->ws, &out->ws_count);
}

static void audit_compute_ws_deltas(struct sm8150_audit_ctx *ctx)
{
	const struct unplugged_baseline *s = &ctx->unplugged_start;
	const struct unplugged_baseline *e = &ctx->unplugged_end;
	u32 i, j, cnt = 0;

	for (i = 0; i < e->ws_count && cnt < SM8150_AUDIT_MAX_WS_SNAP; i++) {
		const struct ws_entry_snap *end_ws = &e->ws[i];
		const struct ws_entry_snap *start_ws = NULL;
		struct ws_delta_row row;

		for (j = 0; j < s->ws_count; j++) {
			if (!strcmp(s->ws[j].name, end_ws->name)) {
				start_ws = &s->ws[j];
				break;
			}
		}

		memset(&row, 0, sizeof(row));
		strscpy(row.name, end_ws->name, sizeof(row.name));
		row.active_at_end = end_ws->active;
		if (start_ws) {
			row.delta_active_count =
				end_ws->active_count - start_ws->active_count;
			row.delta_event_count =
				end_ws->event_count - start_ws->event_count;
			row.delta_wakeup_count =
				end_ws->wakeup_count - start_ws->wakeup_count;
			row.delta_expire_count =
				end_ws->expire_count - start_ws->expire_count;
			row.delta_total_time_ms =
				end_ws->total_time_ms - start_ws->total_time_ms;
			row.delta_prevent_sleep_ms =
				end_ws->prevent_sleep_time_ms -
				start_ws->prevent_sleep_time_ms;
		} else {
			row.delta_active_count = end_ws->active_count;
			row.delta_event_count = end_ws->event_count;
			row.delta_wakeup_count = end_ws->wakeup_count;
			row.delta_expire_count = end_ws->expire_count;
			row.delta_total_time_ms = end_ws->total_time_ms;
			row.delta_prevent_sleep_ms = end_ws->prevent_sleep_time_ms;
		}

		if (row.delta_active_count || row.delta_total_time_ms > 0 ||
		    row.delta_prevent_sleep_ms > 0 || row.active_at_end)
			ctx->ws_deltas[cnt++] = row;
	}

	/* Insertion sort descending by delta_total_time_ms, then active_count. */
	for (i = 1; i < cnt; i++) {
		struct ws_delta_row key = ctx->ws_deltas[i];
		int k = i - 1;

		while (k >= 0 &&
		       (ctx->ws_deltas[k].delta_total_time_ms <
			key.delta_total_time_ms ||
			(ctx->ws_deltas[k].delta_total_time_ms ==
			 key.delta_total_time_ms &&
			 ctx->ws_deltas[k].delta_active_count <
			 key.delta_active_count))) {
			ctx->ws_deltas[k + 1] = ctx->ws_deltas[k];
			k--;
		}
		ctx->ws_deltas[k + 1] = key;
	}
	ctx->ws_delta_count = cnt;
}

static void audit_unplugged_work_fn(struct work_struct *work)
{
	struct sm8150_audit_ctx *ctx =
		container_of(work, struct sm8150_audit_ctx, unplugged_work.work);

	mutex_lock(&ctx->data_lock);
	if (ctx->unplugged_state != UNPLUGGED_GRACE_PENDING) {
		mutex_unlock(&ctx->data_lock);
		return;
	}

	audit_load_cmddb(ctx);
	audit_capture_unplugged_baseline(ctx, &ctx->unplugged_start);
	ctx->unplugged_entries = 0;
	ctx->unplugged_resumes = 0;
	ctx->unplugged_need_resume = false;
	ctx->unplugged_first_snap.valid = false;
	ctx->unplugged_post_rsc_valid = false;
	memset(ctx->wake_gicd_or, 0, sizeof(ctx->wake_gicd_or));
	memset(ctx->wake_spi_hits, 0, sizeof(ctx->wake_spi_hits));
	memset(ctx->wake_gicr_hits, 0, sizeof(ctx->wake_gicr_hits));
	ctx->wake_irq_count = 0;
	ctx->ws_delta_count = 0;

	/* Ensure baseline and counters are visible before arming hooks */
	smp_store_release(&ctx->unplugged_state, UNPLUGGED_ACTIVE);
	mutex_unlock(&ctx->data_lock);
}

static int audit_ssr_notifier_cb(struct notifier_block *nb,
				 unsigned long action, void *data)
{
	struct sm8150_audit_ctx *ctx =
		container_of(nb, struct sm8150_audit_ctx, ssr_nb);
	struct qcom_ssr_notify_data *sdata = data;

	if (!READ_ONCE(ctx->ssr_armed))
		return NOTIFY_DONE;

	if (action == QCOM_SSR_BEFORE_SHUTDOWN) {
		mutex_lock(&ctx->data_lock);
		if (READ_ONCE(ctx->ssr_armed)) {
			if (sdata) {
				ctx->ssr_crashed = sdata->crashed;
				ctx->ssr_crash_type = sdata->crash_type;
			}
			audit_capture_full(ctx, &ctx->ssr_before,
					   "ssr_before_shutdown", false);
		}
		mutex_unlock(&ctx->data_lock);
	} else if (action == QCOM_SSR_AFTER_SHUTDOWN) {
		mutex_lock(&ctx->data_lock);
		if (READ_ONCE(ctx->ssr_armed)) {
			audit_capture_full(ctx, &ctx->ssr_after,
					   "ssr_after_shutdown", false);
			WRITE_ONCE(ctx->ssr_armed, false);
		}
		mutex_unlock(&ctx->data_lock);
	}

	return NOTIFY_OK;
}

/* JSON rendering helpers */

static void seq_json_str(struct seq_file *m, const char *s)
{
	const unsigned char *p = (const unsigned char *)s;

	seq_putc(m, '"');
	if (p) {
		for (; *p; p++) {
			if (*p == '"' || *p == '\\') {
				seq_putc(m, '\\');
				seq_putc(m, *p);
			} else if (*p < 0x20 || *p >= 0x7f) {
				seq_printf(m, "\\u%04x", *p);
			} else {
				seq_putc(m, *p);
			}
		}
	}
	seq_putc(m, '"');
}

static const char *audit_reg_type_str(u8 type)
{
	switch (type) {
	case SM8150_REG_CBCR:
		return "CBCR";
	case SM8150_REG_CMD_RCGR:
		return "CMD_RCGR";
	case SM8150_REG_GDSCR:
		return "GDSCR";
	case SM8150_REG_PLL_MODE:
		return "PLL_MODE";
	default:
		return "UNKNOWN";
	}
}

static const char *audit_spmi_status_str(u8 st)
{
	switch (st) {
	case SPMI_ST_OK:
		return "ok";
	case SPMI_ST_UNMAPPED:
		return "unmapped";
	case SPMI_ST_NO_DEV:
		return "no_spmi_dev";
	case SPMI_ST_DENIED:
		return "denied";
	default:
		return "err";
	}
}

static const char *audit_gate_reason_str(u8 reason)
{
	switch (reason) {
	case AUDIT_GATE_UNMAPPED:
		return "unmapped";
	case AUDIT_GATE_ATOMIC_CTX:
		return "atomic_ctx";
	case AUDIT_GATE_DYNAMIC_PM:
		return "dynamic_pm_unpinned";
	case AUDIT_GATE_RPM_INACTIVE:
		return "rpm_inactive";
	case AUDIT_GATE_MMIO_FAIL:
		return "mmio_gate";
	default:
		return "none";
	}
}

static const char *audit_tcs_group_str(u32 idx)
{
	if (idx <= 1U)
		return "ACTIVE";
	if (idx <= 4U)
		return "SLEEP";
	if (idx <= 7U)
		return "WAKE";
	return "CONTROL";
}

static void seq_print_aoss(struct seq_file *m, const struct aoss_snapshot *aoss)
{
	static const char * const names[SM8150_AUDIT_AOSS_REC_COUNT] = {
		"aosd", "cxsd", "ddr"
	};
	u32 i;
	bool first;

	seq_printf(m, "{\"ptr_offset\":\"0x%08x\",\"cmddb_pa\":\"0x%08x\",\"cmddb_size\":\"0x%08x\",\"magic\":\"0x%08x\",\"record_count\":%u,\"system_sleep\":{",
		   aoss->ptr_offset, aoss->cmddb_pa, aoss->cmddb_size,
		   aoss->magic, aoss->record_count);
	for (i = 0; i < SM8150_AUDIT_AOSS_REC_COUNT; i++) {
		const struct aoss_sleep_rec *r = &aoss->rec[i];

		if (i)
			seq_putc(m, ',');
		seq_printf(m, "\"%s\":{\"stat_type\":\"0x%08x\",\"count\":%u,\"last_entered_at\":%llu,\"last_exited_at\":%llu,\"accumulated_ticks\":%llu,\"accumulated_ms\":%llu}",
			   names[i], r->stat_type, r->count,
			   r->last_entered_at, r->last_exited_at,
			   r->accumulated_duration,
			   audit_ticks_to_ms(r->accumulated_duration));
	}
	seq_puts(m, "},\"subsystems\":{");
	first = true;
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_subsystems); i++) {
		const struct aoss_sleep_rec *r = &aoss->subsys[i];

		if (!aoss->subsys_valid[i])
			continue;
		if (!first)
			seq_putc(m, ',');
		first = false;
		seq_printf(m, "\"%s\":{\"count\":%u,\"last_entered_at\":%llu,\"last_exited_at\":%llu,\"accumulated_ticks\":%llu,\"accumulated_ms\":%llu}",
			   sm8150_audit_subsystems[i].name, r->count,
			   r->last_entered_at, r->last_exited_at,
			   r->accumulated_duration,
			   audit_ticks_to_ms(r->accumulated_duration));
	}
	seq_puts(m, "}}");
}

static void seq_print_rsc(struct seq_file *m, const struct sm8150_audit_ctx *ctx,
			  const struct rsc_snapshot *rsc)
{
	u32 t, c;
	u64 ctl_wakeup = (((u64)(rsc->ctl_tcs_hi & 0xffffffU)) << 32) |
			 rsc->ctl_tcs_lo;

	seq_printf(m, "{\"global\":{\"drv_id\":\"0x%08x\",\"solver_cfg\":\"0x%08x\",\"prnt_chld\":\"0x%08x\"},\"drv2\":{\"drv_id\":\"0x%08x\",\"ctl_tcs_hi\":\"0x%08x\",\"ctl_tcs_lo\":\"0x%08x\",\"ctl_wakeup_valid\":%s,\"ctl_wakeup_ticks\":%llu,\"irq_enable\":\"0x%08x\",\"irq_status\":\"0x%08x\",\"wait_cmpl\":\"0x%08x\"},\"tcs\":[",
		   rsc->glob_drv_id, rsc->glob_solver_cfg, rsc->glob_prnt_chld,
		   rsc->drv2_id, rsc->ctl_tcs_hi, rsc->ctl_tcs_lo,
		   (rsc->ctl_tcs_hi & BIT(31)) ? "true" : "false",
		   ctl_wakeup, rsc->irq_enable, rsc->irq_status, rsc->wait_cmpl);

	for (t = 0; t < SM8150_AUDIT_RSC_NUM_TCS; t++) {
		const struct rsc_tcs_snap *ts = &rsc->tcs[t];
		bool first_cmd = true;

		if (t)
			seq_putc(m, ',');
		seq_printf(m, "{\"index\":%u,\"group\":\"%s\",\"control\":\"0x%08x\",\"status\":\"0x%08x\",\"idle\":%s,\"cmd_enable\":\"0x%04x\",\"cmds\":[",
			   t, audit_tcs_group_str(t), ts->control, ts->status,
			   (ts->status & BIT(0)) ? "true" : "false",
			   ts->cmd_enable & 0xffffU);

		for (c = 0; c < SM8150_AUDIT_RSC_NUM_CMDS; c++) {
			char res_name[32];

			if (!(ts->cmd_enable & BIT(c)))
				continue;
			audit_resolve_cmddb(ctx, ts->cmd[c].addr, res_name,
					    sizeof(res_name));
			if (!first_cmd)
				seq_putc(m, ',');
			first_cmd = false;
			seq_printf(m, "{\"slot\":%u,\"msgid\":\"0x%08x\",\"addr\":\"0x%05x\",\"res\":",
				   c, ts->cmd[c].msgid, ts->cmd[c].addr);
			seq_json_str(m, res_name);
			seq_printf(m, ",\"data\":\"0x%08x\",\"status\":\"0x%08x\",\"resp\":\"0x%08x\"}",
				   ts->cmd[c].data, ts->cmd[c].status,
				   ts->cmd[c].resp_data);
		}
		seq_puts(m, "]}");
	}

	if (rsc->cache_valid) {
		u32 i;

		seq_printf(m, "],\"cache_dirty\":%s,\"cache_truncated\":%s,\"cache_reqs\":[",
			   rsc->cache_dirty ? "true" : "false",
			   rsc->cache_truncated ? "true" : "false");
		for (i = 0; i < rsc->cache_req_count; i++) {
			const struct rsc_cache_req_snap *req =
				&rsc->cache_reqs[i];
			char res_name[32];

			audit_resolve_cmddb(ctx, req->addr, res_name,
					    sizeof(res_name));
			if (i)
				seq_putc(m, ',');
			seq_printf(m, "{\"addr\":\"0x%05x\",\"res\":",
				   req->addr);
			seq_json_str(m, res_name);
			seq_printf(m, ",\"sleep_val\":\"0x%08x\",\"wake_val\":\"0x%08x\"}",
				   req->sleep_val, req->wake_val);
		}
		seq_puts(m, "]}");
	} else {
		seq_puts(m, "],\"cache_dirty\":null,\"cache_reqs\":null}");
	}
}

static void seq_print_cc_list(struct seq_file *m,
			      const struct cc_block_snap *hdr,
			      const struct sm8150_audit_cc_reg *defs,
			      const u32 *vals, size_t count)
{
	size_t i;

	if (hdr && hdr->gated_off) {
		seq_printf(m, "{\"gated_off\":true,\"failed_gate_pa\":\"0x%08x\",\"failed_gate_val\":\"0x%08x\",\"regs\":[]}",
			   hdr->fail_gate_pa, hdr->fail_gate_val);
		return;
	}

	seq_puts(m, "{\"gated_off\":false,\"regs\":[");
	for (i = 0; i < count; i++) {
		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"name\":\"%s\",\"pa\":\"0x%08x\",\"type\":\"%s\",\"val\":\"0x%08x\"}",
			   defs[i].name, defs[i].pa,
			   audit_reg_type_str(defs[i].type), vals[i]);
	}
	seq_puts(m, "]}");
}

static void seq_print_pending_bits(struct seq_file *m, const u32 *banks,
				   u32 num_banks, u32 start_bank)
{
	u32 i, bit;
	bool first = true;

	seq_putc(m, '[');
	for (i = start_bank; i < num_banks; i++) {
		u32 mask = banks[i];

		while (mask) {
			u32 intid;

			bit = __ffs(mask);
			mask &= ~BIT(bit);
			intid = i * 32U + bit;
			if (!first)
				seq_putc(m, ',');
			first = false;
			seq_printf(m, "{\"intid\":%u,\"spi\":%u}",
				   intid, intid >= 32U ? intid - 32U : 0U);
		}
	}
	seq_putc(m, ']');
}

static void seq_print_snapshot(struct seq_file *m,
			       const struct sm8150_audit_ctx *ctx,
			       const struct hw_audit_snapshot *snap)
{
	size_t i;
	bool first;

	if (!snap->valid) {
		seq_puts(m, "null");
		return;
	}

	seq_printf(m, "{\"capture_point\":\"%s\",\"boottime_ns\":%llu,\"arch_timer_cnt\":%llu,",
		   snap->capture_point ? snap->capture_point : "unknown",
		   snap->boottime_ns, snap->arch_timer_cnt);

	/* Plane 1 */
	seq_puts(m, "\"plane1\":{\"aoss\":");
	seq_print_aoss(m, &snap->aoss);
	seq_printf(m, ",\"pdc_global\":{\"subsys_active_summary\":\"0x%08x\",\"sleep_ready_qdss_mask\":\"0x%08x\"},\"apps_rsc\":",
		   snap->pdc_glob_active, snap->pdc_glob_qdss);
	seq_print_rsc(m, ctx, &snap->rsc);
	seq_printf(m, ",\"spmi\":{\"hw_ver\":\"0x%08x\",\"num_apids\":%u,\"regulators\":[",
		   snap->spmi_hw_ver, snap->spmi_num_apids);

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_spmi_regs); i++) {
		const struct sm8150_audit_spmi_reg *def = &sm8150_audit_spmi_regs[i];
		const struct spmi_reg_snap *r = &snap->spmi_regs[i];
		u32 vset_mv = ((u32)r->vset_ub << 8) | r->vset_lb;
		u32 vvalid_mv = ((u32)r->vset_valid_ub << 8) | r->vset_valid_lb;

		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"pmic\":\"%s\",\"vrm\":\"%s\",\"dt_alias\":\"%s\",\"class\":\"%s\",\"sid\":%u,\"ppid\":\"0x%03x\",\"apid\":%u,\"obsrvr_cfg\":\"0x%08x\",\"status\":\"%s\",\"rc\":%d",
			   def->pmic, def->vrm_name, def->dt_alias, def->cls,
			   def->sid, def->ppid, r->apid, r->obsrvr_cfg,
			   audit_spmi_status_str(r->status), r->rc);
		if (r->status == SPMI_ST_OK)
			seq_printf(m, ",\"type\":\"0x%02x\",\"subtype\":\"0x%02x\",\"status1\":\"0x%02x\",\"vset_mv\":%u,\"vset_valid_mv\":%u,\"mode_ctl\":\"0x%02x\",\"en_ctl\":\"0x%02x\",\"%s\":\"0x%02x\",\"enabled\":%s,\"vreg_ready\":%s",
				   r->type, r->subtype, r->status1,
				   vset_mv, vvalid_mv, r->mode_ctl, r->en_ctl,
				   def->has_pd_ctl ? "pd_ctl" : "bob_config",
				   r->tail_val,
				   (r->en_ctl & BIT(7)) ? "true" : "false",
				   (r->status1 & BIT(7)) ? "true" : "false");
		seq_putc(m, '}');
	}

	seq_puts(m, "],\"clocks\":[");
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_spmi_clks); i++) {
		const struct sm8150_audit_spmi_clk *def = &sm8150_audit_spmi_clks[i];
		const struct spmi_clk_snap *c = &snap->spmi_clks[i];

		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"pmic\":\"%s\",\"vrm\":\"%s\",\"clk\":\"%s\",\"sid\":%u,\"ppid\":\"0x%03x\",\"apid\":%u,\"obsrvr_cfg\":\"0x%08x\",\"status\":\"%s\",\"rc\":%d",
			   def->pmic, def->vrm_name, def->clk_name, def->sid,
			   def->ppid, c->apid, c->obsrvr_cfg,
			   audit_spmi_status_str(c->status), c->rc);
		if (c->status == SPMI_ST_OK)
			seq_printf(m, ",\"type\":\"0x%02x\",\"subtype\":\"0x%02x\",\"status1\":\"0x%02x\",\"div_ctl1\":\"0x%02x\",\"pc_ctl\":\"0x%02x\",\"en_ctl\":\"0x%02x\",\"pd_ctl\":\"0x%02x\",\"enabled\":%s,\"clk_ok\":%s",
				   c->type, c->subtype, c->status1,
				   c->div_ctl1, c->pc_ctl, c->en_ctl, c->pd_ctl,
				   (c->en_ctl & BIT(7)) ? "true" : "false",
				   (c->status1 & BIT(7)) ? "true" : "false");
		seq_putc(m, '}');
	}
	seq_puts(m, "]}},");

	/* Plane 2 */
	seq_puts(m, "\"plane2\":{\"gcc\":");
	seq_print_cc_list(m, NULL, sm8150_audit_gcc_regs, snap->gcc_vals,
			  ARRAY_SIZE(sm8150_audit_gcc_regs));
	seq_puts(m, ",\"gpu_cc\":");
	seq_print_cc_list(m, &snap->gpucc_hdr, sm8150_audit_gpucc_regs,
			  snap->gpucc_vals, ARRAY_SIZE(sm8150_audit_gpucc_regs));
	seq_puts(m, ",\"video_cc\":");
	seq_print_cc_list(m, &snap->videocc_hdr, sm8150_audit_videocc_regs,
			  snap->videocc_vals, ARRAY_SIZE(sm8150_audit_videocc_regs));
	seq_puts(m, ",\"cam_cc\":");
	seq_print_cc_list(m, &snap->camcc_hdr, sm8150_audit_camcc_regs,
			  snap->camcc_vals, ARRAY_SIZE(sm8150_audit_camcc_regs));
	seq_puts(m, ",\"disp_cc\":");
	seq_print_cc_list(m, &snap->dispcc_hdr, sm8150_audit_dispcc_regs,
			  snap->dispcc_vals, ARRAY_SIZE(sm8150_audit_dispcc_regs));
	seq_printf(m, ",\"refgen\":{\"bias_en\":\"0x%08x\",\"bg_ctrl\":\"0x%08x\",\"enabled\":%s}},",
		   snap->refgen_bias_en, snap->refgen_bg_ctrl,
		   ((snap->refgen_bias_en & 0x7U) == 0x7U) ? "true" : "false");

	/* Plane 3 */
	seq_printf(m, "\"plane3\":{\"apps_smmu\":{\"scr0\":\"0x%08x\",\"idr0\":\"0x%08x\",\"idr1\":\"0x%08x\",\"sgfsr\":\"0x%08x\",\"sgfsynr0\":\"0x%08x\",\"sgfsynr1\":\"0x%08x\",\"num_smrg\":%u,\"num_cb\":%u,\"valid_streams\":[",
		   snap->apps_smmu.scr0, snap->apps_smmu.idr0, snap->apps_smmu.idr1,
		   snap->apps_smmu.sgfsr, snap->apps_smmu.sgfsynr0,
		   snap->apps_smmu.sgfsynr1, snap->apps_smmu.num_smrg,
		   snap->apps_smmu.num_cb);
	first = true;
	for (i = 0; i < snap->apps_smmu.num_smrg; i++) {
		u32 smr = snap->apps_smmu.smr[i];
		u32 s2cr = snap->apps_smmu.s2cr[i];

		if (!(smr & BIT(31)))
			continue;
		if (!first)
			seq_putc(m, ',');
		first = false;
		seq_printf(m, "{\"idx\":%zu,\"smr\":\"0x%08x\",\"sid\":\"0x%04x\",\"mask\":\"0x%04x\",\"s2cr\":\"0x%08x\",\"type\":%u,\"cbndx\":%u}",
			   i, smr, smr & 0x7fffU, (smr >> 16) & 0x7fffU,
			   s2cr, (s2cr >> 16) & 0x3U, s2cr & 0xffU);
	}
	seq_puts(m, "],\"context_banks\":[");
	first = true;
	for (i = 0; i < snap->apps_smmu.num_cb; i++) {
		const struct smmu_cb_snap *cb = &snap->apps_smmu.cb[i];

		if (!cb->valid)
			continue;
		if (!first)
			seq_putc(m, ',');
		first = false;
		seq_printf(m, "{\"cb\":%zu,\"sctlr\":\"0x%08x\",\"fsr\":\"0x%08x\",\"fsynr0\":\"0x%08x\",\"hupcf\":%s,\"cfre\":%s}",
			   i, cb->sctlr, cb->fsr, cb->fsynr0,
			   (cb->sctlr & BIT(8)) ? "true" : "false",
			   (cb->sctlr & BIT(5)) ? "true" : "false");
	}
	seq_puts(m, "]},\"adreno_smmu\":");

	if (snap->adreno_smmu.gated_off) {
		seq_printf(m, "{\"gated_off\":true,\"gate_reason\":\"%s\",\"failed_gate_pa\":\"0x%08x\",\"failed_gate_val\":\"0x%08x\",\"context_banks\":[]}",
			   audit_gate_reason_str(snap->adreno_smmu.gate_reason),
			   snap->adreno_smmu.fail_gate_pa,
			   snap->adreno_smmu.fail_gate_val);
	} else {
		seq_puts(m, "{\"gated_off\":false,\"context_banks\":[");
		for (i = 0; i < SM8150_AUDIT_ADRENO_NUM_CB; i++) {
			const struct smmu_cb_snap *cb = &snap->adreno_smmu.cb[i];

			if (i)
				seq_putc(m, ',');
			seq_printf(m, "{\"cb\":%zu,\"sctlr\":\"0x%08x\",\"fsr\":\"0x%08x\",\"fsynr0\":\"0x%08x\"}",
				   i, cb->sctlr, cb->fsr, cb->fsynr0);
		}
		seq_puts(m, "]}");
	}

	seq_printf(m, ",\"llcc\":{\"hw_info\":\"0x%08x\",\"common_status0\":\"0x%08x\",\"dis_cap_alloc\":\"0x%08x\",\"pcb_act\":\"0x%08x\",\"slices\":[",
		   snap->llcc.hw_info, snap->llcc.common_status0,
		   snap->llcc.dis_cap_alloc, snap->llcc.pcb_act);
	for (i = 0; i < SM8150_AUDIT_LLCC_NUM_SLICES; i++) {
		const struct llcc_slice_snap *sl = &snap->llcc.slice[i];

		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"id\":%zu,\"status\":\"0x%08x\",\"attr0\":\"0x%08x\",\"attr1\":\"0x%08x\",\"active\":%s,\"ways\":%u}",
			   i, sl->status, sl->attr0, sl->attr1,
			   (sl->status & BIT(0)) ? "true" : "false",
			   (sl->status >> 16) & 0x3fU);
	}
	seq_puts(m, "]},\"epss\":[");
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_epss_domains); i++) {
		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"name\":\"%s\",\"enable\":\"0x%08x\",\"dcvs_ctrl\":\"0x%08x\",\"current_vote\":\"0x%08x\",\"perf_state\":\"0x%08x\"}",
			   sm8150_audit_epss_domains[i].name,
			   snap->epss[i].enable, snap->epss[i].dcvs_ctrl,
			   snap->epss[i].current_vote, snap->epss[i].perf_state);
	}
	seq_puts(m, "],\"noc_qos\":[");
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_noc_ports); i++) {
		const struct sm8150_audit_noc_port *p = &sm8150_audit_noc_ports[i];
		const struct noc_port_snap *ns = &snap->noc[i];

		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"noc\":\"%s\",\"qnode\":\"%s\",\"port\":%u,\"pa\":\"0x%08x\",\"gated_off\":%s",
			   p->noc, p->qnode, p->port_index, p->pa,
			   ns->gated_off ? "true" : "false");
		if (ns->gated_off)
			seq_printf(m, ",\"gate_reason\":\"%s\",\"failed_gate_pa\":\"0x%08x\",\"failed_gate_val\":\"0x%08x\"}",
				   audit_gate_reason_str(ns->gate_reason),
				   ns->fail_gate_pa, ns->fail_gate_val);
		else
			seq_printf(m, ",\"coreid\":\"0x%08x\",\"revid\":\"0x%08x\",\"mainctl_lo\":\"0x%08x\",\"mainctl_hi\":\"0x%08x\",\"limitbw_lo\":\"0x%08x\",\"shaping_lo\":\"0x%08x\"}",
				   ns->coreid, ns->revid, ns->mainctl_lo,
				   ns->mainctl_hi, ns->limitbw_lo, ns->shaping_lo);
	}
	seq_puts(m, "]},");

	/* Plane 4 */
	seq_printf(m, "\"plane4\":{\"pdc\":{\"version\":\"0x%08x\",\"irq_param\":\"0x%08x\",\"irq_enable_banks\":[\"0x%08x\",\"0x%08x\",\"0x%08x\",\"0x%08x\"],\"enabled_pins\":[",
		   snap->pdc.version, snap->pdc.irq_param,
		   snap->pdc.irq_enable[0], snap->pdc.irq_enable[1],
		   snap->pdc.irq_enable[2], snap->pdc.irq_enable[3]);
	first = true;
	for (i = 0; i < SM8150_AUDIT_PDC_NUM_PINS; i++) {
		if (!(snap->pdc.irq_enable[i / 32U] & BIT(i % 32U)))
			continue;
		if (!first)
			seq_putc(m, ',');
		first = false;
		seq_printf(m, "{\"pin\":%zu,\"spi\":%d,\"cfg\":\"0x%08x\"}",
			   i, audit_pdc_pin_to_spi(i), snap->pdc.irq_cfg[i]);
	}
	seq_printf(m, "]},\"gicd\":{\"ctlr\":\"0x%08x\",\"typer\":\"0x%08x\",\"isenabler\":[",
		   snap->gicd.ctlr, snap->gicd.typer);
	for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++)
		seq_printf(m, "%s\"0x%08x\"", i > 1 ? "," : "",
			   snap->gicd.isenabler[i]);
	seq_puts(m, "],\"ispendr\":[");
	for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++)
		seq_printf(m, "%s\"0x%08x\"", i > 1 ? "," : "",
			   snap->gicd.ispendr[i]);
	seq_puts(m, "],\"isactiver\":[");
	for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++)
		seq_printf(m, "%s\"0x%08x\"", i > 1 ? "," : "",
			   snap->gicd.isactiver[i]);
	seq_puts(m, "],\"pending_spis\":");
	seq_print_pending_bits(m, snap->gicd.ispendr,
			       SM8150_AUDIT_GICD_NUM_BANKS, 1);
	seq_puts(m, ",\"active_spis\":");
	seq_print_pending_bits(m, snap->gicd.isactiver,
			       SM8150_AUDIT_GICD_NUM_BANKS, 1);
	seq_puts(m, "},\"gicr\":[");
	for (i = 0; i < SM8150_AUDIT_GICR_NUM_CPUS; i++) {
		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"cpu\":%zu,\"waker\":\"0x%08x\",\"isenabler0\":\"0x%08x\",\"ispendr0\":\"0x%08x\",\"isactiver0\":\"0x%08x\"}",
			   i, snap->gicr[i].waker, snap->gicr[i].isenabler0,
			   snap->gicr[i].ispendr0, snap->gicr[i].isactiver0);
	}
	seq_puts(m, "]}}");
}

static void seq_print_aoss_delta(struct seq_file *m,
				 const struct aoss_snapshot *before,
				 const struct aoss_snapshot *after,
				 u64 duration_ms)
{
	static const char * const names[SM8150_AUDIT_AOSS_REC_COUNT] = {
		"aosd", "cxsd", "ddr"
	};
	u32 i;
	bool first;

	seq_puts(m, "{\"system_sleep\":{");
	for (i = 0; i < SM8150_AUDIT_AOSS_REC_COUNT; i++) {
		u32 d_cnt = after->rec[i].count - before->rec[i].count;
		u64 d_ticks = after->rec[i].accumulated_duration -
			      before->rec[i].accumulated_duration;
		u64 d_ms = audit_ticks_to_ms(d_ticks);
		u64 pct_x100 = duration_ms ?
			       div64_u64(d_ms * 10000ULL, duration_ms) : 0ULL;

		if (i)
			seq_putc(m, ',');
		seq_printf(m, "\"%s\":{\"delta_count\":%u,\"delta_ticks\":%llu,\"delta_ms\":%llu,\"residency_pct\":\"%llu.%02llu\"}",
			   names[i], d_cnt, d_ticks, d_ms,
			   div_u64(pct_x100, 100U), pct_x100 % 100U);
	}
	seq_puts(m, "},\"subsystems\":{");
	first = true;
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_subsystems); i++) {
		u32 d_cnt;
		u64 d_ticks, d_ms;

		if (!before->subsys_valid[i] || !after->subsys_valid[i])
			continue;
		d_cnt = after->subsys[i].count - before->subsys[i].count;
		d_ticks = after->subsys[i].accumulated_duration -
			  before->subsys[i].accumulated_duration;
		d_ms = audit_ticks_to_ms(d_ticks);
		if (!first)
			seq_putc(m, ',');
		first = false;
		seq_printf(m, "\"%s\":{\"delta_count\":%u,\"delta_ticks\":%llu,\"delta_ms\":%llu}",
			   sm8150_audit_subsystems[i].name, d_cnt, d_ticks, d_ms);
	}
	seq_puts(m, "}}");
}

static void seq_print_battery(struct seq_file *m, const struct battery_snap *b)
{
	seq_printf(m, "{\"valid\":%s,\"charge_counter_uah\":%lld,\"voltage_uv\":%lld,\"current_ua\":%lld,\"capacity\":%d,\"status\":%d}",
		   b->valid ? "true" : "false",
		   b->charge_counter_valid ? b->charge_counter_uah : 0LL,
		   b->voltage_valid ? b->voltage_uv : 0LL,
		   b->current_valid ? b->current_ua : 0LL,
		   b->capacity_valid ? b->capacity : -1,
		   b->status_valid ? b->status : -1);
}

/* Debugfs operations */

struct live_open_data {
	struct sm8150_audit_ctx *ctx;
	struct hw_audit_snapshot *snap;
};

static int live_json_show(struct seq_file *m, void *v)
{
	struct live_open_data *od = m->private;

	seq_print_snapshot(m, od->ctx, od->snap);
	seq_putc(m, '\n');
	return 0;
}

static int live_json_open(struct inode *inode, struct file *file)
{
	struct sm8150_audit_ctx *ctx = inode->i_private;
	struct live_open_data *od;
	int ret;

	od = kzalloc_obj(*od);
	if (!od)
		return -ENOMEM;

	od->snap = vzalloc(sizeof(*od->snap));
	if (!od->snap) {
		kfree(od);
		return -ENOMEM;
	}
	od->ctx = ctx;

	mutex_lock(&ctx->data_lock);
	audit_capture_full(ctx, od->snap, "live", false);
	mutex_unlock(&ctx->data_lock);

	ret = single_open_size(file, live_json_show, od, SZ_128K);
	if (ret) {
		vfree(od->snap);
		kfree(od);
	}
	return ret;
}

static int live_json_release(struct inode *inode, struct file *file)
{
	struct seq_file *sf = file->private_data;
	struct live_open_data *od = sf ? sf->private : NULL;
	int ret = single_release(inode, file);

	if (od) {
		vfree(od->snap);
		kfree(od);
	}
	return ret;
}

static const struct file_operations live_json_fops = {
	.owner = THIS_MODULE,
	.open = live_json_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = live_json_release,
};

static ssize_t arm_s2idle_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct sm8150_audit_ctx *ctx = file->private_data;
	char buf[4];
	int len;

	len = scnprintf(buf, sizeof(buf), "%u\n",
			READ_ONCE(ctx->s2idle_armed) ? 1U : 0U);
	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static ssize_t arm_s2idle_write(struct file *file, const char __user *ubuf,
				size_t count, loff_t *ppos)
{
	struct sm8150_audit_ctx *ctx = file->private_data;
	bool val;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->data_lock);
	if (val) {
		audit_load_cmddb(ctx);
		ctx->s2idle_snap.valid = false;
		ctx->s2idle_post.valid = false;
		ctx->s2idle_need_resume = false;
	}
	WRITE_ONCE(ctx->s2idle_armed, val);
	mutex_unlock(&ctx->data_lock);
	return count;
}

static const struct file_operations arm_s2idle_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = arm_s2idle_read,
	.write = arm_s2idle_write,
	.llseek = default_llseek,
};

static int s2idle_json_show(struct seq_file *m, void *v)
{
	struct sm8150_audit_ctx *ctx = m->private;
	u32 i;

	mutex_lock(&ctx->data_lock);
	seq_printf(m, "{\"armed\":%s,\"captured\":%s,\"post_wake_captured\":%s,\"pre_wfi\":",
		   READ_ONCE(ctx->s2idle_armed) ? "true" : "false",
		   ctx->s2idle_snap.valid ? "true" : "false",
		   ctx->s2idle_post.valid ? "true" : "false");
	seq_print_snapshot(m, ctx, &ctx->s2idle_snap);
	seq_puts(m, ",\"post_wake\":");
	if (!ctx->s2idle_post.valid) {
		seq_puts(m, "null");
	} else {
		u64 dticks = ctx->s2idle_post.arch_timer_cnt -
			     ctx->s2idle_snap.arch_timer_cnt;
		u64 dms = audit_ticks_to_ms(dticks);

		seq_printf(m, "{\"arch_timer_cnt\":%llu,\"sleep_ticks\":%llu,\"sleep_ms\":%llu,\"pm_wakeup_irq\":%u,\"aoss\":",
			   ctx->s2idle_post.arch_timer_cnt, dticks, dms,
			   ctx->s2idle_post.wakeup_irq);
		seq_print_aoss(m, &ctx->s2idle_post.aoss);
		seq_puts(m, ",\"aoss_delta\":");
		seq_print_aoss_delta(m, &ctx->s2idle_snap.aoss,
				     &ctx->s2idle_post.aoss, dms);
		seq_puts(m, ",\"post_flush_apps_rsc\":");
		seq_print_rsc(m, ctx, &ctx->s2idle_post.rsc);
		seq_puts(m, ",\"gicd_ispendr\":[");
		for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++)
			seq_printf(m, "%s\"0x%08x\"", i > 1 ? "," : "",
				   ctx->s2idle_post.gicd_ispendr[i]);
		seq_puts(m, "],\"pending_spis\":");
		seq_print_pending_bits(m, ctx->s2idle_post.gicd_ispendr,
				       SM8150_AUDIT_GICD_NUM_BANKS, 1);
		seq_puts(m, ",\"gicr_ispendr0\":[");
		for (i = 0; i < SM8150_AUDIT_GICR_NUM_CPUS; i++)
			seq_printf(m, "%s\"0x%08x\"", i ? "," : "",
				   ctx->s2idle_post.gicr_ispendr0[i]);
		seq_puts(m, "]}");
	}
	seq_puts(m, "}\n");
	mutex_unlock(&ctx->data_lock);
	return 0;
}

static int s2idle_json_open(struct inode *inode, struct file *file)
{
	return single_open_size(file, s2idle_json_show, inode->i_private,
				SZ_128K);
}

static const struct file_operations s2idle_json_fops = {
	.owner = THIS_MODULE,
	.open = s2idle_json_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const char *audit_unplugged_state_str(int st)
{
	switch (st) {
	case UNPLUGGED_GRACE_PENDING:
		return "grace_pending";
	case UNPLUGGED_ACTIVE:
		return "active";
	case UNPLUGGED_COMPLETED:
		return "completed";
	default:
		return "idle";
	}
}

static ssize_t arm_unplugged_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct sm8150_audit_ctx *ctx = file->private_data;
	char buf[48];
	int st, len;
	u32 grace;

	mutex_lock(&ctx->data_lock);
	st = ctx->unplugged_state;
	grace = ctx->unplugged_grace_sec;
	mutex_unlock(&ctx->data_lock);

	len = scnprintf(buf, sizeof(buf), "%u %s\n", grace,
			audit_unplugged_state_str(st));
	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static ssize_t arm_unplugged_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct sm8150_audit_ctx *ctx = file->private_data;
	u32 sec;
	int ret;

	ret = kstrtou32_from_user(ubuf, count, 10, &sec);
	if (ret)
		return ret;
	if (sec > SM8150_AUDIT_MAX_GRACE_SEC)
		return -EINVAL;

	mutex_lock(&ctx->ctrl_lock);
	cancel_delayed_work_sync(&ctx->unplugged_work);

	mutex_lock(&ctx->data_lock);
	ctx->unplugged_grace_sec = sec;
	ctx->unplugged_need_resume = false;
	if (sec == 0) {
		/* Pairs with smp_load_acquire() in suspend/resume hooks */
		smp_store_release(&ctx->unplugged_state, UNPLUGGED_IDLE);
	} else {
		/* Pairs with smp_load_acquire() in suspend/resume hooks */
		smp_store_release(&ctx->unplugged_state, UNPLUGGED_GRACE_PENDING);
		queue_delayed_work(system_freezable_wq, &ctx->unplugged_work,
				   secs_to_jiffies(sec));
	}
	mutex_unlock(&ctx->data_lock);
	mutex_unlock(&ctx->ctrl_lock);
	return count;
}

static const struct file_operations arm_unplugged_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = arm_unplugged_read,
	.write = arm_unplugged_write,
	.llseek = default_llseek,
};

static int unplugged_json_show(struct seq_file *m, void *v)
{
	struct sm8150_audit_ctx *ctx = m->private;
	const struct unplugged_baseline *s, *e;
	u64 dur_ms;
	s64 delta_uah = 0, avg_ua = 0;
	u64 abs_ua;
	u32 i, bit;
	bool first;

	mutex_lock(&ctx->data_lock);
	if (ctx->unplugged_state != UNPLUGGED_COMPLETED) {
		seq_printf(m, "{\"state\":\"%s\",\"grace_sec\":%u}\n",
			   audit_unplugged_state_str(ctx->unplugged_state),
			   ctx->unplugged_grace_sec);
		mutex_unlock(&ctx->data_lock);
		return 0;
	}

	s = &ctx->unplugged_start;
	e = &ctx->unplugged_end;
	dur_ms = (e->boottime_ns > s->boottime_ns) ?
		 div_u64(e->boottime_ns - s->boottime_ns, NSEC_PER_MSEC) : 0ULL;
	if (s->batt.charge_counter_valid && e->batt.charge_counter_valid) {
		delta_uah = s->batt.charge_counter_uah - e->batt.charge_counter_uah;
		if (dur_ms)
			avg_ua = div64_s64(delta_uah * 3600000LL, (s64)dur_ms);
	}
	abs_ua = avg_ua < 0 ? (u64)(-avg_ua) : (u64)avg_ua;

	seq_printf(m, "{\"state\":\"completed\",\"grace_sec\":%u,\"t_start_ns\":%llu,\"t_end_ns\":%llu,\"duration_ms\":%llu,\"s2idle_entries\":%u,\"s2idle_resumes\":%u,\"syscore_entries\":%u,\"syscore_resumes\":%u,\"battery\":{\"start\":",
		   ctx->unplugged_grace_sec, s->boottime_ns, e->boottime_ns,
		   dur_ms, ctx->unplugged_entries, ctx->unplugged_resumes,
		   ctx->unplugged_entries, ctx->unplugged_resumes);
	seq_print_battery(m, &s->batt);
	seq_puts(m, ",\"end\":");
	seq_print_battery(m, &e->batt);
	seq_printf(m, ",\"delta_uah\":%lld,\"avg_drain_ua\":%lld,\"avg_drain_ma\":\"%s%llu.%02llu\"},\"aoss_start\":",
		   delta_uah, avg_ua, avg_ua < 0 ? "-" : "",
		   div_u64(abs_ua, 1000U), div_u64(abs_ua % 1000U, 10U));
	seq_print_aoss(m, &s->aoss);
	seq_puts(m, ",\"aoss_end\":");
	seq_print_aoss(m, &e->aoss);
	seq_puts(m, ",\"aoss_delta\":");
	seq_print_aoss_delta(m, &s->aoss, &e->aoss, dur_ms);

	seq_printf(m, ",\"suspend_stats\":{\"start\":{\"success\":%u,\"fail\":%u,\"total_hw_sleep\":%llu},\"end\":{\"success\":%u,\"fail\":%u,\"total_hw_sleep\":%llu},\"delta\":{\"success\":%u,\"fail\":%u,\"total_hw_sleep\":%llu}},\"wakeup_sources_delta\":[",
		   s->sstats.success, s->sstats.fail, s->sstats.total_hw_sleep,
		   e->sstats.success, e->sstats.fail, e->sstats.total_hw_sleep,
		   e->sstats.success - s->sstats.success,
		   e->sstats.fail - s->sstats.fail,
		   e->sstats.total_hw_sleep - s->sstats.total_hw_sleep);

	for (i = 0; i < ctx->ws_delta_count; i++) {
		const struct ws_delta_row *r = &ctx->ws_deltas[i];

		if (i)
			seq_putc(m, ',');
		seq_puts(m, "{\"name\":");
		seq_json_str(m, r->name);
		seq_printf(m, ",\"delta_active_count\":%lu,\"delta_event_count\":%lu,\"delta_wakeup_count\":%lu,\"delta_expire_count\":%lu,\"delta_total_time_ms\":%lld,\"delta_prevent_sleep_ms\":%lld,\"active_at_end\":%s}",
			   r->delta_active_count, r->delta_event_count,
			   r->delta_wakeup_count, r->delta_expire_count,
			   r->delta_total_time_ms, r->delta_prevent_sleep_ms,
			   r->active_at_end ? "true" : "false");
	}

	seq_puts(m, "],\"wake_irq_histogram\":{\"gicd_ispendr_or\":[");
	for (i = 1; i < SM8150_AUDIT_GICD_NUM_BANKS; i++)
		seq_printf(m, "%s\"0x%08x\"", i > 1 ? "," : "",
			   ctx->wake_gicd_or[i]);
	seq_puts(m, "],\"spi_hits\":[");
	first = true;
	for (i = 32; i < SM8150_AUDIT_MAX_SPI; i++) {
		if (!ctx->wake_spi_hits[i])
			continue;
		if (!first)
			seq_putc(m, ',');
		first = false;
		seq_printf(m, "{\"intid\":%u,\"spi\":%u,\"hits\":%u}",
			   i, i - 32U, ctx->wake_spi_hits[i]);
	}
	seq_puts(m, "],\"gicr_ppi_hits\":[");
	first = true;
	for (i = 0; i < SM8150_AUDIT_GICR_NUM_CPUS; i++) {
		for (bit = 0; bit < 32U; bit++) {
			if (!ctx->wake_gicr_hits[i][bit])
				continue;
			if (!first)
				seq_putc(m, ',');
			first = false;
			seq_printf(m, "{\"cpu\":%u,\"intid\":%u,\"hits\":%u}",
				   i, bit, ctx->wake_gicr_hits[i][bit]);
		}
	}
	seq_puts(m, "],\"pm_wakeup_irq_hits\":[");
	for (i = 0; i < ctx->wake_irq_count; i++) {
		if (i)
			seq_putc(m, ',');
		seq_printf(m, "{\"irq\":%u,\"hits\":%u}",
			   ctx->wake_irqs[i].irq, ctx->wake_irqs[i].hits);
	}
	seq_puts(m, "]},\"first_s2idle_post_flush_rsc\":");
	if (ctx->unplugged_post_rsc_valid)
		seq_print_rsc(m, ctx, &ctx->unplugged_post_rsc);
	else
		seq_puts(m, "null");

	seq_puts(m, ",\"first_s2idle_snapshot\":");
	seq_print_snapshot(m, ctx, &ctx->unplugged_first_snap);
	seq_puts(m, "}\n");
	mutex_unlock(&ctx->data_lock);
	return 0;
}

static int unplugged_json_open(struct inode *inode, struct file *file)
{
	struct sm8150_audit_ctx *ctx = inode->i_private;

	mutex_lock(&ctx->data_lock);
	if (ctx->unplugged_state == UNPLUGGED_ACTIVE) {
		/* Disarm hooks before sampling T_end baseline */
		smp_store_release(&ctx->unplugged_state, UNPLUGGED_COMPLETED);
		ctx->unplugged_need_resume = false;
		audit_capture_unplugged_baseline(ctx, &ctx->unplugged_end);
		audit_compute_ws_deltas(ctx);
	}
	mutex_unlock(&ctx->data_lock);

	return single_open_size(file, unplugged_json_show, ctx, SZ_256K);
}

static const struct file_operations unplugged_json_fops = {
	.owner = THIS_MODULE,
	.open = unplugged_json_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t arm_ssr_read(struct file *file, char __user *ubuf,
			    size_t count, loff_t *ppos)
{
	struct sm8150_audit_ctx *ctx = file->private_data;
	char buf[4];
	int len;

	len = scnprintf(buf, sizeof(buf), "%u\n",
			READ_ONCE(ctx->ssr_armed) ? 1U : 0U);
	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static ssize_t arm_ssr_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct sm8150_audit_ctx *ctx = file->private_data;
	bool val;
	int ret;

	ret = kstrtobool_from_user(ubuf, count, &val);
	if (ret)
		return ret;

	mutex_lock(&ctx->data_lock);
	if (val) {
		audit_load_cmddb(ctx);
		ctx->ssr_before.valid = false;
		ctx->ssr_after.valid = false;
		ctx->ssr_crashed = false;
		ctx->ssr_crash_type = 0;
	}
	WRITE_ONCE(ctx->ssr_armed, val);
	mutex_unlock(&ctx->data_lock);
	return count;
}

static const struct file_operations arm_ssr_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = arm_ssr_read,
	.write = arm_ssr_write,
	.llseek = default_llseek,
};

static int ssr_json_show(struct seq_file *m, void *v)
{
	struct sm8150_audit_ctx *ctx = m->private;

	mutex_lock(&ctx->data_lock);
	seq_printf(m, "{\"armed\":%s,\"before_captured\":%s,\"after_captured\":%s,\"crashed\":%s,\"crash_type\":%d,\"before_shutdown\":",
		   READ_ONCE(ctx->ssr_armed) ? "true" : "false",
		   ctx->ssr_before.valid ? "true" : "false",
		   ctx->ssr_after.valid ? "true" : "false",
		   ctx->ssr_crashed ? "true" : "false",
		   ctx->ssr_crash_type);
	seq_print_snapshot(m, ctx, &ctx->ssr_before);
	seq_puts(m, ",\"after_shutdown\":");
	seq_print_snapshot(m, ctx, &ctx->ssr_after);
	seq_puts(m, "}\n");
	mutex_unlock(&ctx->data_lock);
	return 0;
}

static int ssr_json_open(struct inode *inode, struct file *file)
{
	return single_open_size(file, ssr_json_show, inode->i_private, SZ_256K);
}

static const struct file_operations ssr_json_fops = {
	.owner = THIS_MODULE,
	.open = ssr_json_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static void audit_unmap_mmio(struct sm8150_audit_ctx *ctx)
{
	size_t i;

	if (ctx->aoss_s15)
		iounmap(ctx->aoss_s15);
	if (ctx->pdc_global)
		iounmap(ctx->pdc_global);
	if (ctx->rsc_glob)
		iounmap(ctx->rsc_glob);
	if (ctx->rsc_drv2)
		iounmap(ctx->rsc_drv2);
	if (ctx->spmi_core)
		iounmap(ctx->spmi_core);
	if (ctx->spmi_obsrvr)
		iounmap(ctx->spmi_obsrvr);
	for (i = 0; i < ARRAY_SIZE(ctx->gcc_runs); i++)
		if (ctx->gcc_runs[i])
			iounmap(ctx->gcc_runs[i]);
	for (i = 0; i < ARRAY_SIZE(ctx->gpucc_aps); i++)
		if (ctx->gpucc_aps[i])
			iounmap(ctx->gpucc_aps[i]);
	if (ctx->videocc)
		iounmap(ctx->videocc);
	if (ctx->camcc)
		iounmap(ctx->camcc);
	if (ctx->dispcc)
		iounmap(ctx->dispcc);
	if (ctx->refgen)
		iounmap(ctx->refgen);
	if (ctx->apps_smmu_gr)
		iounmap(ctx->apps_smmu_gr);
	if (ctx->apps_smmu_cb)
		iounmap(ctx->apps_smmu_cb);
	if (ctx->adreno_cb)
		iounmap(ctx->adreno_cb);
	if (ctx->llcc_trp)
		iounmap(ctx->llcc_trp);
	if (ctx->llcc_cmn)
		iounmap(ctx->llcc_cmn);
	for (i = 0; i < ARRAY_SIZE(ctx->epss); i++)
		if (ctx->epss[i])
			iounmap(ctx->epss[i]);
	for (i = 0; i < ARRAY_SIZE(ctx->noc_pages); i++)
		if (ctx->noc_pages[i])
			iounmap(ctx->noc_pages[i]);
	if (ctx->pdc_apps)
		iounmap(ctx->pdc_apps);
	if (ctx->gicd)
		iounmap(ctx->gicd);
	if (ctx->gicr)
		iounmap(ctx->gicr);
}

static int audit_map_mmio(struct sm8150_audit_ctx *ctx)
{
	size_t i;

	ctx->aoss_s15 = ioremap(SM8150_AUDIT_AOSS_S15_BASE,
				SM8150_AUDIT_AOSS_S15_SIZE);
	ctx->pdc_global = ioremap(SM8150_AUDIT_PDC_GLOBAL_BASE,
				  SM8150_AUDIT_PDC_GLOBAL_SIZE);
	ctx->rsc_glob = ioremap(SM8150_AUDIT_RSC_GLOB_BASE,
				SM8150_AUDIT_RSC_GLOB_SIZE);
	ctx->rsc_drv2 = ioremap(SM8150_AUDIT_RSC_DRV2_BASE,
				SM8150_AUDIT_RSC_DRV2_SIZE);
	ctx->spmi_core = ioremap(SM8150_AUDIT_SPMI_CORE_BASE,
				 SM8150_AUDIT_SPMI_CORE_SIZE);
	ctx->spmi_obsrvr = ioremap(SM8150_AUDIT_SPMI_OBSRVR_BASE,
				   SM8150_AUDIT_SPMI_OBSRVR_SIZE);

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_gcc_runs); i++)
		ctx->gcc_runs[i] = ioremap(sm8150_audit_gcc_runs[i].base,
					   sm8150_audit_gcc_runs[i].size);
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_gpucc_apertures); i++)
		ctx->gpucc_aps[i] = ioremap(sm8150_audit_gpucc_apertures[i].base,
					    sm8150_audit_gpucc_apertures[i].size);

	ctx->videocc = ioremap(SM8150_AUDIT_VIDEOCC_BASE,
			       SM8150_AUDIT_VIDEOCC_SIZE);
	ctx->camcc = ioremap(SM8150_AUDIT_CAMCC_BASE, SM8150_AUDIT_CAMCC_SIZE);
	ctx->dispcc = ioremap(SM8150_AUDIT_DISPCC_BASE, SM8150_AUDIT_DISPCC_SIZE);
	ctx->refgen = ioremap(SM8150_AUDIT_REFGEN_BASE, SM8150_AUDIT_REFGEN_SIZE);

	ctx->apps_smmu_gr = ioremap(SM8150_AUDIT_APPS_SMMU_GR_BASE,
				    SM8150_AUDIT_APPS_SMMU_GR_SIZE);
	ctx->apps_smmu_cb = ioremap(SM8150_AUDIT_APPS_SMMU_CB_BASE,
				    SM8150_AUDIT_APPS_SMMU_CB_SIZE);
	ctx->adreno_cb = ioremap(SM8150_AUDIT_ADRENO_CB_BASE,
				 SM8150_AUDIT_ADRENO_CB_SIZE);
	ctx->llcc_trp = ioremap(SM8150_AUDIT_LLCC_TRP_BASE,
				SM8150_AUDIT_LLCC_TRP_SIZE);
	ctx->llcc_cmn = ioremap(SM8150_AUDIT_LLCC_CMN_BASE,
				SM8150_AUDIT_LLCC_CMN_SIZE);

	for (i = 0; i < ARRAY_SIZE(sm8150_audit_epss_domains); i++)
		ctx->epss[i] = ioremap(sm8150_audit_epss_domains[i].base,
				       sm8150_audit_epss_domains[i].size);
	for (i = 0; i < ARRAY_SIZE(sm8150_audit_noc_pages); i++)
		ctx->noc_pages[i] = ioremap(sm8150_audit_noc_pages[i], PAGE_SIZE);

	ctx->pdc_apps = ioremap(SM8150_AUDIT_PDC_APPS_BASE,
				SM8150_AUDIT_PDC_APPS_SIZE);
	ctx->gicd = ioremap(SM8150_AUDIT_GICD_BASE, SM8150_AUDIT_GICD_SIZE);
	ctx->gicr = ioremap(SM8150_AUDIT_GICR_BASE, SM8150_AUDIT_GICR_SIZE);

	if (!ctx->aoss_s15 || !ctx->pdc_global || !ctx->rsc_glob ||
	    !ctx->rsc_drv2 || !ctx->spmi_core || !ctx->spmi_obsrvr ||
	    !ctx->pdc_apps || !ctx->gicd || !ctx->gicr) {
		audit_unmap_mmio(ctx);
		return -ENOMEM;
	}
	return 0;
}

static int __init sm8150_hw_audit_init(void)
{
	struct sm8150_audit_ctx *ctx;
	int ret;

	if (!of_machine_is_compatible("qcom,sm8150"))
		return 0;

	ctx = vzalloc(sizeof(*ctx));
	if (!ctx)
		return -ENOMEM;

	mutex_init(&ctx->ctrl_lock);
	mutex_init(&ctx->data_lock);
	INIT_DELAYED_WORK(&ctx->unplugged_work, audit_unplugged_work_fn);

	ret = audit_map_mmio(ctx);
	if (ret) {
		vfree(ctx);
		return ret;
	}

	audit_load_cmddb(ctx);
	audit_init_spmi(ctx);
	audit_init_rsc_drv(ctx);

	ctx->dbg_dir = debugfs_create_dir("sm8150_hw_audit", NULL);
	if (IS_ERR_OR_NULL(ctx->dbg_dir)) {
		audit_put_rsc_drv(ctx);
		audit_unmap_mmio(ctx);
		vfree(ctx);
		return -ENODEV;
	}

	debugfs_create_file("live_json", 0400, ctx->dbg_dir, ctx,
			    &live_json_fops);
	debugfs_create_file("arm_s2idle_once", 0600, ctx->dbg_dir, ctx,
			    &arm_s2idle_fops);
	debugfs_create_file("s2idle_json", 0400, ctx->dbg_dir, ctx,
			    &s2idle_json_fops);
	debugfs_create_file("arm_unplugged_grace_sec", 0600, ctx->dbg_dir, ctx,
			    &arm_unplugged_fops);
	debugfs_create_file("unplugged_json", 0400, ctx->dbg_dir, ctx,
			    &unplugged_json_fops);
	debugfs_create_file("arm_ssr_once", 0600, ctx->dbg_dir, ctx,
			    &arm_ssr_fops);
	debugfs_create_file("ssr_json", 0400, ctx->dbg_dir, ctx,
			    &ssr_json_fops);

	audit_ctx = ctx;

	ctx->syscore.ops = &audit_syscore_ops;
	ctx->syscore.data = ctx;
	register_syscore(&ctx->syscore);

#ifdef CONFIG_SUSPEND
	s2idle_set_ops(&audit_s2idle_ops);
#endif

	ctx->ssr_nb.notifier_call = audit_ssr_notifier_cb;
	ctx->ssr_handle = qcom_register_ssr_notifier("mpss", &ctx->ssr_nb);
	if (IS_ERR(ctx->ssr_handle)) {
		pr_warn("mpss SSR notifier registration failed: %ld\n",
			PTR_ERR(ctx->ssr_handle));
		ctx->ssr_handle = NULL;
	}

	pr_info("initialized 4-plane read-only audit (%u CMD-DB, %u SPMI APIDs)\n",
		ctx->cmddb_count, ctx->spmi_num_apids);
	return 0;
}
late_initcall_sync(sm8150_hw_audit_init);
