// SPDX-License-Identifier: GPL-2.0-only
/*
 * In-kernel memory retention policy for OnePlus SM8150 Project ICE builds.
 *
 * Detects Project ICE Android 14 on normal OnePlus SM8150 boots, stages the
 * adjusted QTI perfconfigstore.xml and system_dlkm build.prop via a brief
 * per-cred SELinux helper domain before PID 1 enters second-stage init, and
 * applies the DeviceConfig retention profile once sys.boot_completed=1.
 */

#include <linux/atomic.h>
#include <linux/cred.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/kernel_read_file.h>
#include <linux/mm.h>
#include <linux/mount.h>
#include <linux/mutex.h>
#include <linux/namei.h>
#include <linux/oneplus/boot_mode.h>
#include <linux/oneplus/sm8150.h>
#include <linux/path.h>
#include <linux/printk.h>
#include <linux/sched/task.h>
#include <linux/security.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/swap.h>
#include <linux/umh.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <linux/xattr.h>
#include <uapi/linux/mount.h>

#define ICE_BUILD_PROP_PATH		"/system/build.prop"
#define ICE_PERF_XML_PATH		"/vendor/etc/perf/perfconfigstore.xml"
#define ICE_BOOST_XML_PATH		"/vendor/etc/perf/perfboostsconfig.xml"
#define ICE_SYSTEM_DLKM_DIR		"/system_dlkm"
#define ICE_SYSTEM_DLKM_PROP_PATH	"/system_dlkm/etc/build.prop"
#define ICE_STAGE_DIR			"/dev/.neptune_mem"
#define ICE_STAGE_DLKM_DIR		"/dev/.neptune_mem/dlkm"
#define ICE_STAGE_DLKM_ETC_DIR		"/dev/.neptune_mem/dlkm/etc"
#define ICE_STAGE_DLKM_PROP_PATH	"/dev/.neptune_mem/dlkm/etc/build.prop"
#define ICE_STAGE_PERF_XML_PATH		"/dev/.neptune_mem/perfconfigstore.xml"
#define ICE_STAGE_BOOST_XML_PATH	"/dev/.neptune_mem/perfboostsconfig.xml"
#define ICE_BOOST_LAUNCH_RESOURCES	\
	"0x40C70000, 45, 0x40C60000, 1, 0x40CDC000, 1, 0x40400000, 1, 0x42C10000, 1, 0x42804000, 1, 0x4281C000, 1500"
#define ICE_BOOST_SCROLL_RESOURCES	\
	"0x40C70000, 35, 0x40C60000, 1, 0x40CDC000, 1, 0x42804000, 2"
#define ICE_HELPER_CTX			"u:r:neptune_mem_helper:s0"
#define ICE_SYSTEM_DLKM_CTX		"u:object_r:system_dlkm_file:s0"
#define ICE_VENDOR_CONFIGS_CTX		"u:object_r:vendor_configs_file:s0"
#define ICE_STAGE_RO_BIND_FLAGS		(MS_BIND | MS_REMOUNT | MS_RDONLY | \
					 MS_NOSUID | MS_NODEV | MS_NOEXEC)
#define ICE_STAGE2_POLL_MS		1000
#define ICE_STAGE2_MAX_TRIES		120
#define ICE_VM_SWAPPINESS		140
#define ICE_WMARK_SCALE_FACTOR		20
#define ICE_MIN_FREE_KBYTES		32768
#define ICE_VM_REENFORCE_DELAY_MS	8000

struct ice_memory_profile {
	unsigned int cached;
	unsigned int partial_ms;
	unsigned int complete_ms;
	unsigned int scrit_complete_ms;
};

static const struct ice_memory_profile ice_profiles[] = {
	{ 96, 200, 350, 550 },
	{ 128, 250, 400, 650 },
	{ 192, 250, 400, 650 },
};

static const char ice_stage2_script_fmt[] =
	"[ \"$(/system/bin/getprop sys.boot_completed)\" = 1 ] || exit 11\n"
	"/system/bin/setprop persist.sys.fflag.override.settings_enable_monitor_phantom_procs false &&\n"
	"/system/bin/cmd device_config set_sync_disabled_for_tests persistent &&\n"
	"/system/bin/cmd device_config put activity_manager kill_bg_restricted_cached_idle false &&\n"
	"(/system/bin/cmd device_config delete activity_manager max_cached_processes || true) &&\n"
	"/system/bin/cmd device_config put activity_manager max_cached_processes %u &&\n"
	"/system/bin/cmd device_config put activity_manager max_phantom_processes %u &&\n"
	"/system/bin/cmd device_config put activity_manager use_compaction false &&\n"
	"/system/bin/cmd device_config put activity_manager use_oom_re_ranking false &&\n"
	"/system/bin/cmd device_config put activity_manager use_tiered_cached_adj false &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot use_freezer true &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_debounce_timeout 15000 &&\n"
	"(/system/bin/cmd device_config delete activity_manager_native_boot freeze_binder_divisor || true) &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_enabled false &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_divisor 2 &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_threshold 100 &&\n"
	"/system/bin/cmd device_config put activity_manager_native_boot freeze_binder_offset 50 &&\n"
	"/system/bin/cmd device_config put lmkd_native use_psi true &&\n"
	"/system/bin/cmd device_config put lmkd_native use_minfree_levels false &&\n"
	"/system/bin/cmd device_config put lmkd_native psi_partial_stall_ms %u &&\n"
	"/system/bin/cmd device_config put lmkd_native psi_complete_stall_ms %u &&\n"
	"/system/bin/cmd device_config put lmkd_native swap_free_low_percentage 5 &&\n"
	"/system/bin/cmd device_config put lmkd_native swap_util_max 95 &&\n"
	"/system/bin/cmd device_config put lmkd_native thrashing_limit 100 &&\n"
	"/system/bin/cmd device_config put lmkd_native thrashing_limit_critical 200 &&\n"
	"/system/bin/cmd device_config put lmkd_native thrashing_limit_decay 25 &&\n"
	"/system/bin/cmd device_config put lmkd_native kill_heaviest_task true &&\n"
	"/system/bin/cmd device_config put lmkd_native kill_timeout_ms 250 &&\n"
	"/system/bin/cmd device_config put device_idle light_after_inactive_to 60000 &&\n"
	"/system/bin/cmd device_config put device_idle light_idle_to 300000 &&\n"
	"/system/bin/cmd device_config put device_idle inactive_to 300000 &&\n"
	"/system/bin/cmd device_config put device_idle sensing_to 0 &&\n"
	"/system/bin/cmd device_config put device_idle locating_to 0 &&\n"
	"/system/bin/cmd device_config put device_idle location_accuracy 20.0 &&\n"
	"/system/bin/cmd device_config put device_idle motion_inactive_to 120000 &&\n"
	"/system/bin/cmd device_config put device_idle idle_after_inactive_to 300000 &&\n"
	"/system/bin/cmd device_config put device_idle idle_pending_to 120000 &&\n"
	"/system/bin/cmd device_config put device_idle max_idle_pending_to 300000 &&\n"
	"/system/bin/cmd device_config put device_idle idle_to 3600000 &&\n"
	"(echo 0-7 > /dev/cpuset/top-app/cpus || true) &&\n"
	"(echo 0-7 > /dev/cpuset/foreground/cpus || true) &&\n"
	"([ ! -f /dev/cpuset/foreground/boost/cpus ] || echo 0-7 > /dev/cpuset/foreground/boost/cpus || true) &&\n"
	"(echo 0-7 > /dev/cpuset/system-background/cpus || true) &&\n"
	"(echo 0-7 > /dev/cpuset/restricted/cpus || true) &&\n"
	"(echo 0-2 > /dev/cpuset/background/cpus || true) &&\n"
	"(/system/bin/lmkd --reinit || true) &&\n"
	"/system/bin/setprop lmkd.reinit 1\n";

static const struct ice_memory_profile *ice_profile;
static char *ice_perf_xml;
static char *ice_boost_xml;
static unsigned int ice_stage2_tries;
static DEFINE_MUTEX(ice_probe_lock);
static bool ice_probed;
static atomic_t ice_started = ATOMIC_INIT(0);

static void ice_stage2_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(ice_stage2_work, ice_stage2_work_fn);
static void ice_vm_reenforce_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(ice_vm_reenforce_work, ice_vm_reenforce_work_fn);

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

static char *ice_xml_find_uncommented(char *xml, const char *needle)
{
	char *p = xml;

	while (*p) {
		char *hit = strstr(p, needle);
		char *cmt;

		if (!hit)
			return NULL;

		cmt = strstr(p, "<!--");
		if (!cmt || hit < cmt)
			return hit;

		p = strstr(cmt + 4, "-->");
		if (!p)
			return NULL;
		p += 3;
	}

	return NULL;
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
	pos = ice_xml_find_uncommented(xml, needle);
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

	insert_at = ice_xml_find_uncommented(xml, "</PerfConfigs>");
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

static char *ice_build_perf_xml(const char *raw, size_t len,
				const struct ice_memory_profile *prof)
{
	char cached_str[16], partial_str[16], complete_str[16], scrit_str[16];
	const struct {
		const char *name;
		const char *val;
	} updates[] = {
		{ "ro.lmk.use_psi", "true" },
		{ "ro.lmk.use_new_strategy_dup", "false" },
		{ "ro.lmk.nstrat_psi_partial_ms", partial_str },
		{ "ro.lmk.psi_partial_stall_ms", partial_str },
		{ "ro.lmk.nstrat_psi_complete_ms", complete_str },
		{ "ro.lmk.psi_complete_stall_ms", complete_str },
		{ "ro.lmk.psi_scrit_complete_stall_ms", scrit_str },
		{ "ro.lmk.cache_percent", "35" },
		{ "ro.lmk.kill_heaviest_task", "true" },
		{ "ro.lmk.kill_heaviest_task_dup", "true" },
		{ "ro.lmk.kill_timeout_ms", "250" },
		{ "ro.lmk.kill_timeout_ms_dup", "250" },
		{ "ro.lmk.thrashing_limit", "100" },
		{ "ro.lmk.thrashing_threshold", "100" },
		{ "ro.lmk.thrashing_limit_decay", "25" },
		{ "ro.lmk.thrashing_decay", "25" },
		{ "ro.lmk.swap_free_low_percentage", "5" },
		{ "ro.lmk.nstrat_low_swap", "5" },
		{ "ro.lmk.swap_util_max", "95" },
		{ "ro.vendor.qti.sys.fw.bg_apps_limit", cached_str },
		{ "ro.vendor.qti.sys.fw.bservice_enable", "true" },
		{ "ro.vendor.qti.sys.fw.bservice_limit", "16" },
		{ "ro.vendor.qti.sys.fw.bservice_age", "10000" },
		{ "ro.vendor.qti.sys.fw.use_trim_settings", "false" },
	};
	char *cur, *next;
	int i;

	if (!len || memchr(raw, '\0', len))
		return NULL;

	snprintf(cached_str, sizeof(cached_str), "%u", prof->cached);
	snprintf(partial_str, sizeof(partial_str), "%u", prof->partial_ms);
	snprintf(complete_str, sizeof(complete_str), "%u", prof->complete_ms);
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

	return cur;
}

static char *ice_xml_set_span_attr(char *xml, size_t start_off, size_t *end_off,
				   const char *attr, const char *val)
{
	size_t span_len = *end_off - start_off;
	size_t attr_len = strlen(attr);
	size_t val_len = strlen(val);
	char *span = xml + start_off;
	char *pos, *val_start, *val_end, *out;
	size_t prefix_len, suffix_len, insert_off;

	pos = strnstr(span, attr, span_len);
	if (pos) {
		val_start = pos + attr_len;
		val_end = memchr(val_start, '"',
				 (xml + *end_off) - val_start);
		if (!val_end)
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
		*end_off = *end_off + val_len - (size_t)(val_end - val_start);
		return out;
	}

	insert_off = *end_off;
	if (insert_off > start_off && xml[insert_off - 1] == '/')
		insert_off--;

	out = kasprintf(GFP_KERNEL, "%.*s %s%s\"%s", (int)insert_off, xml,
			attr, val, xml + insert_off);
	if (!out)
		return NULL;

	*end_off += 1 + attr_len + val_len + 1;
	return out;
}

static bool ice_xml_span_matches_target(const char *span, size_t span_len)
{
	const char *tgt, *val_start, *val_end;

	tgt = strnstr(span, "Target=\"", span_len);
	if (!tgt)
		return true;

	val_start = tgt + strlen("Target=\"");
	val_end = memchr(val_start, '"', (span + span_len) - val_start);
	if (!val_end)
		return false;

	return strnstr(val_start, "msmnile", (size_t)(val_end - val_start));
}

static char *ice_xml_insert_boost(char *xml, const char *id,
				  const char *timeout, const char *resources)
{
	char *insert_at = ice_xml_find_uncommented(xml, "</PerfBoost>");
	size_t prefix_len;

	if (!insert_at)
		insert_at = ice_xml_find_uncommented(xml, "</BoostConfigs>");
	if (!insert_at)
		return xml;

	while (insert_at > xml &&
	       (insert_at[-1] == ' ' || insert_at[-1] == '\t'))
		insert_at--;

	prefix_len = (size_t)(insert_at - xml);
	return kasprintf(GFP_KERNEL,
			 "%.*s        <Config Id=\"%s\" Type=\"1\" Enable=\"true\" Timeout=\"%s\" Target=\"msmnile\" Resources=\"%s\" />\n%s",
			 (int)prefix_len, xml, id, timeout, resources,
			 insert_at);
}

static char *ice_build_perf_boosts_xml(const char *raw, size_t len)
{
	char *cur, *next;
	size_t off = 0;
	bool has_launch = false;
	bool has_scroll = false;

	if (!len || memchr(raw, '\0', len))
		return NULL;

	cur = kmemdup_nul(raw, len, GFP_KERNEL);
	if (!cur)
		return NULL;

	while (cur[off]) {
		char *tag = ice_xml_find_uncommented(cur + off, "<Config");
		char *tag_end;
		size_t start_off, end_off, span_len;
		bool is_launch, is_scroll, is_drag, is_t1, is_t2, is_t3, is_t4;

		if (!tag)
			break;

		start_off = (size_t)(tag - cur);
		if (tag[7] != ' ' && tag[7] != '\t' &&
		    tag[7] != '\n' && tag[7] != '\r') {
			off = start_off + 7;
			continue;
		}

		tag_end = strchr(tag, '>');
		if (!tag_end)
			break;
		end_off = (size_t)(tag_end - cur);
		span_len = end_off - start_off;

		if (!ice_xml_span_matches_target(tag, span_len)) {
			off = end_off + 1;
			continue;
		}

		is_launch = strnstr(tag, "Id=\"0x00001081\"", span_len);
		is_scroll = strnstr(tag, "Id=\"0x00001080\"", span_len);
		is_drag = strnstr(tag, "Id=\"0x00001087\"", span_len);
		is_t1 = strnstr(tag, "Type=\"1\"", span_len);
		is_t2 = strnstr(tag, "Type=\"2\"", span_len);
		is_t3 = strnstr(tag, "Type=\"3\"", span_len);
		is_t4 = strnstr(tag, "Type=\"4\"", span_len);

		if (is_launch && (is_t1 || is_t2)) {
			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Enable=\"", "true");
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;

			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Timeout=\"", "1500");
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;

			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Resources=\"",
						     ICE_BOOST_LAUNCH_RESOURCES);
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;
			if (is_t1)
				has_launch = true;
		} else if (is_launch && is_t3) {
			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Enable=\"", "false");
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;

			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Resources=\"", "");
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;
		} else if ((is_scroll && (is_t1 || is_t2 || is_t4)) ||
			   (is_drag && is_t1)) {
			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Enable=\"", "true");
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;

			next = ice_xml_set_span_attr(cur, start_off, &end_off,
						     "Resources=\"",
						     ICE_BOOST_SCROLL_RESOURCES);
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;
			if (is_scroll && is_t1)
				has_scroll = true;
		}

		off = end_off + 1;
	}

	if (!has_launch) {
		next = ice_xml_insert_boost(cur, "0x00001081", "1500",
					    ICE_BOOST_LAUNCH_RESOURCES);
		if (next != cur) {
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;
		}
	}

	if (!has_scroll) {
		next = ice_xml_insert_boost(cur, "0x00001080", "0",
					    ICE_BOOST_SCROLL_RESOURCES);
		if (next != cur) {
			kfree(cur);
			if (!next)
				return NULL;
			cur = next;
		}
	}

	return cur;
}

static int ice_prepare_helper_cred(struct cred **cred_out)
{
	struct cred *cred;
	u32 sid;
	int ret;

	ret = security_secctx_to_secid(ICE_HELPER_CTX, strlen(ICE_HELPER_CTX),
				       &sid);
	if (ret)
		return ret;

	cred = prepare_kernel_cred(&init_task);
	if (!cred)
		return -ENOMEM;

	selinux_oneplus_ice_set_cred_sid(cred, sid);
	*cred_out = cred;
	return 0;
}

static int ice_mount(const char *dev, const char *dir, const char *type,
		     unsigned long flags, void *data)
{
	struct path path;
	int ret;

	ret = kern_path(dir, LOOKUP_FOLLOW, &path);
	if (ret)
		return ret;

	ret = path_mount(dev, &path, type, flags, data);
	path_put(&path);
	return ret;
}

static int ice_umount(const char *dir, int flags)
{
	struct path path;
	int ret;

	ret = kern_path(dir, LOOKUP_MOUNTPOINT | LOOKUP_FOLLOW, &path);
	if (ret)
		return ret;

	/* path_umount() consumes path on both success and failure. */
	return path_umount(&path, flags);
}

static int ice_set_mode_and_ctx(const struct path *path, umode_t mode,
				const char *ctx)
{
	struct inode *inode = d_inode(path->dentry);
	struct iattr attr = {
		.ia_valid = ATTR_MODE | ATTR_CTIME,
		.ia_mode = (mode & S_IALLUGO) | (inode->i_mode & ~S_IALLUGO),
	};
	u32 sid;
	int ret;

	ret = security_secctx_to_secid(ctx, strlen(ctx), &sid);
	if (ret)
		return ret;

	ret = mnt_want_write(path->mnt);
	if (ret)
		return ret;

	inode_lock(inode);
	ret = notify_change(mnt_idmap(path->mnt), path->dentry, &attr, NULL);
	if (!ret)
		ret = __vfs_setxattr_noperm(mnt_idmap(path->mnt), path->dentry,
					    XATTR_NAME_SELINUX, ctx,
					    strlen(ctx) + 1, 0);
	inode_unlock(inode);
	mnt_drop_write(path->mnt);
	return ret;
}

static int ice_mkdir(const char *dir, umode_t mode, const char *ctx)
{
	struct path parent, path;
	struct dentry *dentry;
	int ret = 0;

	dentry = start_creating_path(AT_FDCWD, dir, &parent, LOOKUP_DIRECTORY);
	if (IS_ERR(dentry))
		return PTR_ERR(dentry);

	dentry = vfs_mkdir(mnt_idmap(parent.mnt), d_inode(parent.dentry),
			   dentry, mode, NULL);
	if (IS_ERR(dentry))
		ret = PTR_ERR(dentry);
	end_creating_path(&parent, dentry);
	if (ret)
		return ret;

	if (!ctx)
		return 0;

	ret = kern_path(dir, LOOKUP_FOLLOW | LOOKUP_DIRECTORY, &path);
	if (ret)
		return ret;

	ret = ice_set_mode_and_ctx(&path, mode, ctx);
	path_put(&path);
	return ret;
}

static int ice_rmdir(const char *dir)
{
	struct path path;
	struct dentry *dentry;
	int ret;

	dentry = start_removing_path(dir, &path);
	if (IS_ERR(dentry))
		return PTR_ERR(dentry);

	ret = vfs_rmdir(mnt_idmap(path.mnt), d_inode(path.dentry), dentry,
			NULL);
	end_removing_path(&path, dentry);
	return ret;
}

static int ice_write_file(const char *path, const void *buf, size_t len,
			  umode_t mode, const char *ctx)
{
	struct file *file;
	loff_t pos = 0;
	int ret;

	file = filp_open(path, O_WRONLY | O_CREAT | O_TRUNC, mode);
	if (IS_ERR(file))
		return PTR_ERR(file);

	while (pos < len) {
		ssize_t written;

		written = kernel_write(file, buf + pos, len - pos, &pos);
		if (written <= 0) {
			ret = written < 0 ? written : -EIO;
			goto out_close;
		}
	}

	ret = ice_set_mode_and_ctx(&file->f_path, mode, ctx);
out_close:
	filp_close(file, NULL);
	return ret;
}

static int ice_bind_mount_ro(const char *src, const char *dst)
{
	int ret;

	ret = ice_mount(src, dst, NULL, MS_BIND, NULL);
	if (ret)
		return ret;

	ret = ice_mount("none", dst, NULL, ICE_STAGE_RO_BIND_FLAGS, NULL);
	if (ret)
		ice_umount(dst, MNT_DETACH);

	return ret;
}

static int ice_stage_dlkm(unsigned int cached)
{
	struct path path;
	char prop[256];
	int len, ret;

	if (kern_path(ICE_SYSTEM_DLKM_DIR, LOOKUP_FOLLOW | LOOKUP_DIRECTORY,
		      &path))
		return 0;
	path_put(&path);

	if (!kern_path(ICE_SYSTEM_DLKM_PROP_PATH, LOOKUP_FOLLOW, &path)) {
		path_put(&path);
		return 0;
	}

	len = snprintf(prop, sizeof(prop),
		       "ro.vendor.qti.sys.fw.bg_apps_limit=%u\n"
		       "ro.vendor.qti.sys.fw.bservice_enable=true\n"
		       "ro.vendor.qti.sys.fw.bservice_limit=16\n"
		       "ro.vendor.qti.sys.fw.bservice_age=10000\n"
		       "ro.vendor.qti.sys.fw.use_trim_settings=false\n",
		       cached);
	if (len <= 0 || len >= sizeof(prop))
		return -EINVAL;

	ret = ice_mkdir(ICE_STAGE_DLKM_DIR, 0755, ICE_SYSTEM_DLKM_CTX);
	if (ret)
		return ret;

	ret = ice_mkdir(ICE_STAGE_DLKM_ETC_DIR, 0755, ICE_SYSTEM_DLKM_CTX);
	if (ret)
		return ret;

	ret = ice_write_file(ICE_STAGE_DLKM_PROP_PATH, prop, len, 0644,
			     ICE_SYSTEM_DLKM_CTX);
	if (ret)
		return ret;

	return ice_bind_mount_ro(ICE_STAGE_DLKM_DIR, ICE_SYSTEM_DLKM_DIR);
}

static int ice_stage_vendor_xml(const char *stage_path, const char *dst_path,
				const char *xml)
{
	struct path path;
	bool is_reg;
	int ret;

	if (!xml)
		return 0;

	if (kern_path(dst_path, LOOKUP_FOLLOW, &path))
		return 0;
	is_reg = d_is_reg(path.dentry);
	path_put(&path);
	if (!is_reg)
		return 0;

	ret = ice_write_file(stage_path, xml, strlen(xml), 0644,
			     ICE_VENDOR_CONFIGS_CTX);
	if (ret)
		return ret;

	return ice_bind_mount_ro(stage_path, dst_path);
}

static int ice_stage1_mount(const struct ice_memory_profile *prof,
			    const char *xml, const char *boost_xml)
{
	const struct cred *old_cred;
	struct cred *cred;
	char *opts;
	int ret, stage_ret = 0, umount_ret;
	bool mounted = false;

	ret = ice_prepare_helper_cred(&cred);
	if (ret)
		return ret;

	/* path_mount() NUL-terminates data_page[PAGE_SIZE - 1]. */
	opts = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (!opts) {
		put_cred(cred);
		return -ENOMEM;
	}
	strscpy(opts, "size=512k,mode=0755", PAGE_SIZE);

	old_cred = override_creds(cred);

	ret = ice_mkdir(ICE_STAGE_DIR, 0755, NULL);
	if (ret)
		goto out_revert;

	ret = ice_mount("tmpfs", ICE_STAGE_DIR, "tmpfs",
			MS_NOSUID | MS_NODEV | MS_NOEXEC, opts);
	if (ret)
		goto out_rmdir;
	mounted = true;

	ret = ice_mount("none", ICE_STAGE_DIR, NULL, MS_PRIVATE, NULL);
	if (ret)
		goto out_umount;

	ret = ice_stage_dlkm(prof->cached);
	if (ret) {
		pr_warn("oneplus-ice-memory: failed to stage %s (%d)\n",
			ICE_SYSTEM_DLKM_PROP_PATH, ret);
		stage_ret = ret;
	}

	ret = ice_stage_vendor_xml(ICE_STAGE_PERF_XML_PATH,
				   ICE_PERF_XML_PATH, xml);
	if (ret) {
		pr_warn("oneplus-ice-memory: failed to stage %s (%d)\n",
			ICE_PERF_XML_PATH, ret);
		if (!stage_ret)
			stage_ret = ret;
	}

	ret = ice_stage_vendor_xml(ICE_STAGE_BOOST_XML_PATH,
				   ICE_BOOST_XML_PATH, boost_xml);
	if (ret)
		pr_warn("oneplus-ice-memory: failed to stage %s (%d)\n",
			ICE_BOOST_XML_PATH, ret);

	ret = stage_ret;

out_umount:
	if (mounted) {
		umount_ret = ice_umount(ICE_STAGE_DIR, MNT_DETACH);
		if (umount_ret && !ret)
			ret = umount_ret;
	}
out_rmdir:
	ice_rmdir(ICE_STAGE_DIR);
out_revert:
	revert_creds(old_cred);
	kfree(opts);
	put_cred(cred);
	return ret;
}

static int ice_umh_init(struct subprocess_info *info, struct cred *new)
{
	u32 sid;
	int ret;

	ret = security_secctx_to_secid(ICE_HELPER_CTX, strlen(ICE_HELPER_CTX),
				       &sid);
	if (ret)
		return ret;

	selinux_oneplus_ice_set_cred_sid(new, sid);
	return 0;
}

static int ice_run_umh(const char *script)
{
	struct subprocess_info *sub_info;
	char *argv[4];
	char *envp[3];

	argv[0] = "/system/bin/sh";
	argv[1] = "-c";
	argv[2] = (char *)script;
	argv[3] = NULL;

	envp[0] = "HOME=/";
	envp[1] = "PATH=/system/bin:/vendor/bin:/system_ext/bin:/product/bin";
	envp[2] = NULL;

	sub_info = call_usermodehelper_setup(argv[0], argv, envp, GFP_KERNEL,
					     ice_umh_init, NULL, NULL);
	if (!sub_info)
		return -ENOMEM;

	/* Bypass CONFIG_STATIC_USERMODEHELPER_PATH for this bounded helper. */
	sub_info->path = argv[0];
	return call_usermodehelper_exec(sub_info, UMH_WAIT_PROC);
}

static void ice_apply_vm_tunables(void)
{
	WRITE_ONCE(vm_swappiness, ICE_VM_SWAPPINESS);
	mm_set_min_free_kbytes(ICE_MIN_FREE_KBYTES);
	mm_set_watermark_scale_factor(ICE_WMARK_SCALE_FACTOR);
}

static void ice_vm_reenforce_work_fn(struct work_struct *work)
{
	ice_apply_vm_tunables();
	pr_info("oneplus-ice-memory: re-enforced swappiness=%d min_free_kbytes=%d wmark_scale=%d\n",
		ICE_VM_SWAPPINESS, ICE_MIN_FREE_KBYTES, ICE_WMARK_SCALE_FACTOR);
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

	ret = ice_run_umh(script);
	kfree(script);
	if (!ret) {
		ice_apply_vm_tunables();
		queue_delayed_work(system_long_wq, &ice_vm_reenforce_work,
				   msecs_to_jiffies(ICE_VM_REENFORCE_DELAY_MS));
		pr_info("oneplus-ice-memory: applied ICE retention policy (cached=%u, swappiness=%d, wmark_scale=%d)\n",
			ice_profile->cached, ICE_VM_SWAPPINESS,
			ICE_WMARK_SCALE_FACTOR);
		return;
	}

retry:
	if (++ice_stage2_tries < ICE_STAGE2_MAX_TRIES)
		queue_delayed_work(system_long_wq, &ice_stage2_work,
				   msecs_to_jiffies(ICE_STAGE2_POLL_MS));
	else
		pr_warn("oneplus-ice-memory: timed out applying ICE DeviceConfig policy (%d)\n",
			ret);
}

bool oneplus_ice_memory_active(void)
{
	return READ_ONCE(ice_profile);
}

void oneplus_ice_memory_probe_rom(void)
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

	/* Guard 1: normal boot on OnePlus SM8150 devices. */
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

	ice_perf_xml = ice_build_perf_xml(buf, len, prof);
	vfree(buf);
	if (!ice_perf_xml)
		goto out_done;

	buf = NULL;
	len = kernel_read_file_from_path(ICE_BOOST_XML_PATH, 0, &buf, SZ_64K,
					 NULL, READING_UNKNOWN);
	if (len > 0) {
		ice_boost_xml = ice_build_perf_boosts_xml(buf, len);
		vfree(buf);
	}

	WRITE_ONCE(ice_profile, prof);

out_done:
	/* Publish ice_profile before marking the one-time ROM probe done. */
	smp_store_release(&ice_probed, true);
out_unlock:
	mutex_unlock(&ice_probe_lock);
}

void oneplus_ice_memory_on_initial_policy_load(void)
{
	int ret;

	if (!READ_ONCE(ice_profile) || !ice_perf_xml ||
	    atomic_xchg(&ice_started, 1))
		return;

	ret = ice_stage1_mount(ice_profile, ice_perf_xml, ice_boost_xml);
	if (ret)
		pr_warn("oneplus-ice-memory: stage-1 VFS staging returned %d\n",
			ret);
	else
		pr_info("oneplus-ice-memory: staged ICE overlay mounts (cached=%u)\n",
			ice_profile->cached);

	queue_delayed_work(system_long_wq, &ice_stage2_work,
			   msecs_to_jiffies(ICE_STAGE2_POLL_MS));

	kfree(ice_perf_xml);
	ice_perf_xml = NULL;
	kfree(ice_boost_xml);
	ice_boost_xml = NULL;
}
