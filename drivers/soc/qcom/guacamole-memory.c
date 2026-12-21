// SPDX-License-Identifier: GPL-2.0-only
/*
 * In-kernel memory retention policy for OnePlus SM8150 Project ICE builds.
 *
 * Detects Project ICE Android 14 on normal Guacamole boots, stages the
 * adjusted QTI perfconfigstore.xml and system_dlkm build.prop via a brief
 * per-cred SELinux helper domain before PID 1 enters second-stage init, and
 * applies the DeviceConfig retention profile once sys.boot_completed=1.
 */

#include <linux/atomic.h>
#include <linux/cred.h>
#include <linux/jiffies.h>
#include <linux/kernel_read_file.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/namei.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/oneplus/guacamole.h>
#include <linux/path.h>
#include <linux/printk.h>
#include <linux/security.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/umh.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define ICE_BUILD_PROP_PATH		"/system/build.prop"
#define ICE_PERF_XML_PATH		"/vendor/etc/perf/perfconfigstore.xml"
#define ICE_HELPER_CTX			"u:r:neptune_mem_helper:s0"
#define ICE_STAGE2_POLL_MS		1000
#define ICE_STAGE2_MAX_TRIES		120

struct ice_memory_profile {
	unsigned int cached;
	unsigned int partial_ms;
	unsigned int complete_ms;
	unsigned int scrit_complete_ms;
};

static const struct ice_memory_profile ice_profiles[] = {
	{ 96, 150, 250, 350 },
	{ 128, 200, 300, 400 },
	{ 192, 250, 400, 500 },
};

static const char ice_stage1_script_fmt[] =
	"d=/mnt/.neptune_mem\n"
	"if ! mkdir -p \"$d\" 2>/dev/null; then\n"
	"  d=/dev/.neptune_mem\n"
	"  mkdir -p \"$d\" || exit 1\n"
	"fi\n"
	"mount -t tmpfs -o size=256k,mode=0755 tmpfs \"$d\" || { rmdir \"$d\" 2>/dev/null; exit 1; }\n"
	"rc=0\n"
	"if [ -d /system_dlkm ] && [ ! -e /system_dlkm/etc/build.prop ]; then\n"
	"  mkdir -p \"$d/dlkm/etc\" &&\n"
	"  printf 'ro.vendor.qti.sys.fw.bg_apps_limit=%u\\n' > \"$d/dlkm/etc/build.prop\" &&\n"
	"  chmod 0755 \"$d/dlkm\" \"$d/dlkm/etc\" &&\n"
	"  chmod 0644 \"$d/dlkm/etc/build.prop\" &&\n"
	"  chcon -R u:object_r:system_dlkm_file:s0 \"$d/dlkm\" &&\n"
	"  mount -o bind \"$d/dlkm\" /system_dlkm &&\n"
	"  mount -o remount,bind,ro,nosuid,nodev,noexec /system_dlkm || rc=$?\n"
	"fi\n"
	"if [ -f " ICE_PERF_XML_PATH " ]; then\n"
	"  printf '%%s' \"$NEPTUNE_PERF_XML\" > \"$d/perfconfigstore.xml\" &&\n"
	"  chmod 0644 \"$d/perfconfigstore.xml\" &&\n"
	"  chcon u:object_r:vendor_configs_file:s0 \"$d/perfconfigstore.xml\" &&\n"
	"  mount -o bind \"$d/perfconfigstore.xml\" " ICE_PERF_XML_PATH " &&\n"
	"  mount -o remount,bind,ro,nosuid,nodev,noexec " ICE_PERF_XML_PATH " || rc=$?\n"
	"fi\n"
	"umount -l \"$d\" || rc=$?\n"
	"rmdir \"$d\" 2>/dev/null || true\n"
	"exit \"$rc\"\n";

static const char ice_stage2_script_fmt[] =
	"[ \"$(/system/bin/getprop sys.boot_completed)\" = 1 ] || exit 11\n"
	"/system/bin/setprop persist.sys.fflag.override.settings_enable_monitor_phantom_procs false &&\n"
	"/system/bin/cmd device_config set_sync_disabled_for_tests persistent &&\n"
	"/system/bin/cmd device_config put activity_manager kill_bg_restricted_cached_idle false &&\n"
	"/system/bin/cmd device_config put activity_manager max_cached_processes %u &&\n"
	"/system/bin/cmd device_config put activity_manager max_phantom_processes %u &&\n"
	"/system/bin/cmd device_config put activity_manager use_compaction false &&\n"
	"/system/bin/cmd device_config put activity_manager use_oom_re_ranking false &&\n"
	"/system/bin/cmd device_config put activity_manager use_tiered_cached_adj false &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot use_freezer true &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_debounce_timeout 10000 &&\n"
	"(/system/bin/cmd device_config delete activity_manager_native_boot freeze_binder_divisor || true) &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_enabled true &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_divisor 2 &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_threshold 100 &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_offset 50 &&\n"
	"/system/bin/cmd device_config put lmkd_native use_psi true &&\n"
	"/system/bin/cmd device_config put lmkd_native use_minfree_levels false &&\n"
	"/system/bin/cmd device_config put lmkd_native psi_partial_stall_ms %u &&\n"
	"/system/bin/cmd device_config put lmkd_native psi_complete_stall_ms %u &&\n"
	"/system/bin/cmd device_config put lmkd_native swap_free_low_percentage 5 &&\n"
	"/system/bin/cmd device_config put lmkd_native swap_util_max 100 &&\n"
	"/system/bin/cmd device_config put lmkd_native thrashing_limit 100 &&\n"
	"/system/bin/cmd device_config put lmkd_native thrashing_limit_critical 200 &&\n"
	"/system/bin/cmd device_config put lmkd_native thrashing_limit_decay 10 &&\n"
	"/system/bin/cmd device_config put lmkd_native kill_heaviest_task false &&\n"
	"/system/bin/cmd device_config put lmkd_native kill_timeout_ms 100 &&\n"
	"/system/bin/setprop lmkd.reinit 1\n";

static const struct ice_memory_profile *ice_profile;
static char *ice_perf_xml_env;
static unsigned int ice_stage2_tries;
static DEFINE_MUTEX(ice_probe_lock);
static bool ice_probed;
static atomic_t ice_started = ATOMIC_INIT(0);

static void ice_stage2_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(ice_stage2_work, ice_stage2_work_fn);

static bool ice_prop_has_line_prefix(const char *buf, size_t len,
				     const char *prefix, bool exact_line)
{
	size_t plen = strlen(prefix);
	size_t pos = 0;

	while (pos < len) {
		const char *nl = memchr(buf + pos, '\n', len - pos);
		size_t line_len = nl ? (size_t)(nl - (buf + pos)) : len - pos;

		if (line_len && buf[pos + line_len - 1] == '\r')
			line_len--;

		if (line_len >= plen && !memcmp(buf + pos, prefix, plen)) {
			if (!exact_line || line_len == plen)
				return true;
		}

		if (!nl)
			break;
		pos = (size_t)(nl - buf) + 1;
	}

	return false;
}

static bool ice_build_prop_matches(const char *buf, size_t len)
{
	return ice_prop_has_line_prefix(buf, len, "ro.ice.", false) &&
	       ice_prop_has_line_prefix(buf, len, "ro.build.version.sdk=34",
					true);
}

static char *ice_xml_set_prop(char *xml, const char *name, const char *val)
{
	char needle[96];
	char *pos, *tag_end, *val_start, *val_end, *insert_at, *out;
	size_t prefix_len, val_len, suffix_len;

	if (snprintf(needle, sizeof(needle), "Name=\"%s\"", name) >=
	    sizeof(needle))
		return NULL;

	val_len = strlen(val);
	pos = strstr(xml, needle);
	if (pos) {
		tag_end = strchr(pos, '>');
		if (!tag_end)
			return NULL;
		val_start = strstr(pos, "Value=\"");
		if (!val_start || val_start >= tag_end)
			return NULL;
		val_start += strlen("Value=\"");
		val_end = strchr(val_start, '"');
		if (!val_end || val_end >= tag_end)
			return NULL;

		prefix_len = (size_t)(val_start - xml);
		suffix_len = strlen(val_end);
		out = kmalloc(prefix_len + val_len + suffix_len + 1,
			      GFP_KERNEL);
		if (!out)
			return NULL;

		memcpy(out, xml, prefix_len);
		memcpy(out + prefix_len, val, val_len);
		memcpy(out + prefix_len + val_len, val_end, suffix_len + 1);
		return out;
	}

	insert_at = strstr(xml, "</PerfConfigs>");
	if (!insert_at)
		return NULL;

	while (insert_at > xml &&
	       (insert_at[-1] == ' ' || insert_at[-1] == '\t'))
		insert_at--;

	prefix_len = (size_t)(insert_at - xml);
	return kasprintf(GFP_KERNEL,
			 "%.*s                <Prop Name=\"%s\" Value=\"%s\" />\n%s",
			 (int)prefix_len, xml, name, val, insert_at);
}

static char *ice_build_perf_xml_env(const char *raw, size_t len,
				    const struct ice_memory_profile *prof)
{
	char cached_str[16], scrit_str[16];
	const struct {
		const char *name;
		const char *val;
	} updates[] = {
		{ "ro.vendor.qti.sys.fw.bg_apps_limit", cached_str },
		{ "ro.lmk.psi_scrit_complete_stall_ms", scrit_str },
		{ "ro.lmk.thrashing_threshold", "100" },
		{ "ro.lmk.nstrat_low_swap", "5" },
	};
	char *cur, *next, *env;
	int i;

	if (!len || memchr(raw, '\0', len))
		return NULL;

	snprintf(cached_str, sizeof(cached_str), "%u", prof->cached);
	snprintf(scrit_str, sizeof(scrit_str), "%u", prof->scrit_complete_ms);

	cur = kmemdup_nul(raw, len, GFP_KERNEL);
	if (!cur)
		return NULL;

	for (i = 0; i < ARRAY_SIZE(updates); i++) {
		next = ice_xml_set_prop(cur, updates[i].name, updates[i].val);
		kfree(cur);
		if (!next)
			return NULL;
		cur = next;
	}

	env = kasprintf(GFP_KERNEL, "NEPTUNE_PERF_XML=%s", cur);
	kfree(cur);
	return env;
}

static int ice_umh_init(struct subprocess_info *info, struct cred *new)
{
	u32 sid;
	int ret;

	ret = security_secctx_to_secid(ICE_HELPER_CTX, strlen(ICE_HELPER_CTX),
				       &sid);
	if (ret)
		return ret;

	selinux_guacamole_set_cred_sid(new, sid);
	return 0;
}

static int ice_run_umh(const char *script, char *extra_env)
{
	struct subprocess_info *sub_info;
	char *argv[4];
	char *envp[4];

	argv[0] = "/system/bin/sh";
	argv[1] = "-c";
	argv[2] = (char *)script;
	argv[3] = NULL;

	envp[0] = "HOME=/";
	envp[1] = "PATH=/system/bin:/vendor/bin:/system_ext/bin:/product/bin";
	envp[2] = extra_env;
	envp[3] = NULL;

	sub_info = call_usermodehelper_setup(argv[0], argv, envp, GFP_KERNEL,
					     ice_umh_init, NULL, NULL);
	if (!sub_info)
		return -ENOMEM;

	/* Bypass CONFIG_STATIC_USERMODEHELPER_PATH for this bounded helper. */
	sub_info->path = argv[0];
	return call_usermodehelper_exec(sub_info, UMH_WAIT_PROC);
}

static void ice_stage2_work_fn(struct work_struct *work)
{
	char *script;
	int ret = -ENOMEM;

	script = kasprintf(GFP_KERNEL, ice_stage2_script_fmt,
			   ice_profile->cached, ice_profile->cached,
			   ice_profile->partial_ms, ice_profile->complete_ms);
	if (!script)
		goto retry;

	ret = ice_run_umh(script, NULL);
	kfree(script);
	if (!ret) {
		pr_info("guacamole-memory: applied ICE retention policy (cached=%u)\n",
			ice_profile->cached);
		return;
	}

retry:
	if (++ice_stage2_tries < ICE_STAGE2_MAX_TRIES)
		queue_delayed_work(system_long_wq, &ice_stage2_work,
				   msecs_to_jiffies(ICE_STAGE2_POLL_MS));
	else
		pr_warn("guacamole-memory: timed out applying ICE DeviceConfig policy (%d)\n",
			ret);
}

bool guacamole_ice_memory_active(void)
{
	return READ_ONCE(ice_profile);
}

void guacamole_ice_memory_probe_rom(void)
{
	const struct ice_memory_profile *prof;
	struct path path;
	void *buf = NULL;
	ssize_t len;
	unsigned long ram_kb;
	bool matched;

	/* Pairs with smp_store_release() below once ROM probing completes. */
	if (smp_load_acquire(&ice_probed))
		return;

	mutex_lock(&ice_probe_lock);
	if (ice_probed)
		goto out_unlock;

	/* Guard 1: normal boot on OnePlus SM8150 (guacamole / guacamoleb). */
	if (!oneplus_sm8150_machine() ||
	    get_boot_mode() != MSM_BOOT_MODE__NORMAL)
		goto out_done;

	/* Guard 2: never activate on OxygenOS 12 layouts with /my_product. */
	if (!kern_path("/my_product", LOOKUP_FOLLOW, &path)) {
		path_put(&path);
		goto out_done;
	}

	/* Guard 3: require Project ICE Android 14 (SDK 34) /system/build.prop. */
	len = kernel_read_file_from_path(ICE_BUILD_PROP_PATH, 0, &buf, SZ_256K,
					 NULL, READING_UNKNOWN);
	if (len <= 0)
		goto out_done;
	matched = ice_build_prop_matches(buf, len);
	vfree(buf);
	if (!matched)
		goto out_done;

	ram_kb = totalram_pages() << (PAGE_SHIFT - 10);
	prof = &ice_profiles[ram_kb < 6500000 ? 0 : ram_kb < 9500000 ? 1 : 2];

	/* Guard 4: read and rewrite /vendor/etc/perf/perfconfigstore.xml. */
	buf = NULL;
	len = kernel_read_file_from_path(ICE_PERF_XML_PATH, 0, &buf, SZ_64K,
					 NULL, READING_UNKNOWN);
	if (len <= 0)
		goto out_done;

	ice_perf_xml_env = ice_build_perf_xml_env(buf, len, prof);
	vfree(buf);
	if (!ice_perf_xml_env)
		goto out_done;

	WRITE_ONCE(ice_profile, prof);

out_done:
	/* Publish ice_profile before marking the one-time ROM probe done. */
	smp_store_release(&ice_probed, true);
out_unlock:
	mutex_unlock(&ice_probe_lock);
}

void guacamole_ice_memory_on_initial_policy_load(void)
{
	char *script;
	int ret;

	if (!READ_ONCE(ice_profile) || !ice_perf_xml_env ||
	    atomic_xchg(&ice_started, 1))
		return;

	script = kasprintf(GFP_KERNEL, ice_stage1_script_fmt,
			   ice_profile->cached);
	if (!script)
		goto out_free;

	ret = ice_run_umh(script, ice_perf_xml_env);
	kfree(script);
	if (ret)
		pr_warn("guacamole-memory: stage-1 staging helper returned %d\n",
			ret);

	queue_delayed_work(system_long_wq, &ice_stage2_work,
			   msecs_to_jiffies(ICE_STAGE2_POLL_MS));

out_free:
	kfree(ice_perf_xml_env);
	ice_perf_xml_env = NULL;
}
