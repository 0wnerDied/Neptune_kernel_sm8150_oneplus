# SPDX-License-Identifier: GPL-2.0-only
"""Regression tests for the boot replay verdicts."""

import unittest

import idle
from run import checkpoints, failure


class ReplayTest(unittest.TestCase):
    def test_equal_size_luns(self):
        geo = {n: {"lun": n} for n in range(6)}
        log = "".join(
            f"[ 1] sd 0:0:0:{n}: [sd{c}] Attached SCSI disk\n[ 1]  sd{c}: sd{c}1\n"
            for n, c in enumerate("abcdef")
        )
        self.assertTrue(checkpoints(log, b"", geo)["lun_map_ok"])
        swapped = log.replace("[sdb]", "[tmp]").replace("[sdc]", "[sdb]").replace("[tmp]", "[sdc]")
        self.assertFalse(checkpoints(swapped, b"", geo)["lun_map_ok"])
        self.assertFalse(checkpoints(log.replace("sdb1", "sdb2"), b"", geo)["partitions_ok"])

    def test_android(self):
        log = "init: starting service 'vold'\nPROP_sys.boot_completed=10\n"
        s = checkpoints(log, b"", {})
        self.assertFalse(s["vold"] or s["boot_completed"])
        s.update(
            mode="ufs",
            goal="storage",
            host_time_limit=True,
            init_count=1,
            lun_map_ok=True,
            partitions_ok=True,
            ufs_done=True,
            async_done=True,
            userspace=True,
            first_stage=True,
            second_stage=True,
            system_mount=True,
            vendor_mount=True,
            selinux_enforcing=True,
            vold=True,
        )
        self.assertIsNone(failure(s))
        s["goal"] = "android"
        self.assertIsNotNone(failure(s))
        s.update(boot_completed=True, zygote_starts=1)
        self.assertIsNone(failure(s))
        self.assertIsNotNone(failure(dict(s, surfaceflinger_abort=True)))

    def test_masked_callbacks(self):
        prefix = (
            "[ 1] scsi host0: ufshcd\n[ 2] Run /init as init process\n"
            "PSCI_TEST\npsci_idle\nY\nqemu-wfi\nTRACE_BEGIN\n"
            "# entries-in-buffer/entries-written: 2/2\n"
        )
        event = (
            "[000] d..1. 1.1: rcu_callback: rhp=(____ptrval____) "
            "func=percpu_ref_switch_to_atomic_rcu\n"
        )
        with self.assertRaisesRegex(ValueError, "Ambiguous"):
            idle.collect(prefix + event * 2 + "TRACE_DONE\n")
