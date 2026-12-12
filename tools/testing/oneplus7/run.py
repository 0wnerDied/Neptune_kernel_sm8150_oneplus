#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Replay a OnePlus boot pair with the local six-LUN Android lab."""

import argparse
import gzip
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAB = Path(
    os.environ.get("ONEPLUS_LAB", HERE if (HERE / "vm").is_dir() else "/mnt/data/Neptune-7-QEMU")
).resolve()
VM = LAB / "vm"
sys.path.insert(
    0, str(VM if (VM / "make_guacamole_boot_pair.py").is_file() else HERE.parents[2] / "scripts")
)
from make_guacamole_boot_pair import (
    FdtNode,
    build_fdt,
    decode_u32_cells,
    parse_boot_v2,
    parse_dtbo_table,
    parse_fdt_nodes,
)


def cell(n):
    return struct.pack(">I", n)


def tree(nodes, path="/"):
    children = tuple(
        tree(nodes, k) for k in nodes if k != "/" and k.rsplit("/", 1)[0] == path.rstrip("/")
    )
    return FdtNode(path.rsplit("/", 1)[-1], tuple(nodes[path].items()), children)


def guest_dtb(work, boot, dtbo, profile, ufs, diagnostic, memory):
    pro = profile.startswith("pro") or diagnostic is not None
    project, hw = (18821, 21) if pro else (18857, 14)
    board = b"oneplus,guacamole" if pro else b"oneplus,guacamoleb"
    if board not in parse_fdt_nodes(boot.dtb)["/"]["compatible"].split(b"\0"):
        raise ValueError("Boot image does not match the selected board")
    matches = []
    for entry in parse_dtbo_table(dtbo)[1]:
        props = entry.root_props
        if profile.endswith("12"):
            ids = decode_u32_cells(props.get("oplus,dtsi_no"))
            pcb = decode_u32_cells(props.get("oplus,pcb_range"))
            supported = len(pcb) == 2 and pcb[0] <= hw < pcb[1]
        else:
            ids = decode_u32_cells(props.get("oem,project-id"))
            supported = hw in decode_u32_cells(props.get("oem,hw-id"))
        if project in ids and supported:
            matches.append(entry)
    if len(matches) != 1:
        raise ValueError(f"Found {len(matches)} matching overlays for {project}/{hw}")
    (work / "board").write_bytes(boot.dtb)
    (work / "overlay").write_bytes(matches[0].payload)
    subprocess.run(
        [VM / "clo-ufdt-apply", "board", "overlay", "merged"],
        cwd=work,
        check=True,
        stdout=subprocess.DEVNULL,
    )
    board_nodes = parse_fdt_nodes((work / "merged").read_bytes())
    if diagnostic:
        # Use only the existing lab image's Android mount description.
        diag = parse_fdt_nodes(diagnostic.read_bytes())
        for key in board_nodes:
            if key.startswith("/firmware/android"):
                board_nodes[key] = diag[key]
    nodes = parse_fdt_nodes((VM / "virt.dtb").read_bytes())
    nodes["/memory@40000000"]["reg"] = struct.pack(">QQ", 0x40000000, memory << 20)
    nodes["/"]["compatible"] += board + b"\0oneplus,sm8150\0"
    for name in ("rng-seed", "kaslr-seed"):
        nodes["/chosen"].pop(name, None)
    nodes["/soc"] = {
        "compatible": b"simple-bus\0",
        "#address-cells": cell(2),
        "#size-cells": cell(2),
        "ranges": b"",
    }
    if ufs:
        nodes["/soc/pcie@10000000"] = nodes.pop("/pcie@10000000")
    else:
        nodes["/soc/ufshc@1d84000"] = nodes.pop("/virtio_mmio@1d84000")
    # Use PSCI standby with the SM8150 little cluster latency values.
    nodes["/cpus/idle-states"] = {"entry-method": b"psci\0"}
    nodes["/cpus/idle-states/qemu-wfi"] = {
        "compatible": b"arm,idle-state\0",
        "phandle": cell(0x9010),
        "arm,psci-suspend-param": cell(0),
        "entry-latency-us": cell(355),
        "exit-latency-us": cell(909),
        "min-residency-us": cell(3934),
    }
    for i in range(4):
        nodes[f"/cpus/cpu@{i}"]["cpu-idle-states"] = cell(0x9010)
    nodes["/firmware"] = {}
    nodes["/reserved-memory"] = {"#address-cells": cell(2), "#size-cells": cell(2), "ranges": b""}
    for path, props in board_nodes.items():
        if path.startswith(("/firmware/android", "/reserved-memory/ramoops@")):
            nodes[path] = {k: v for k, v in props.items() if k not in ("phandle", "linux,phandle")}
    (zone,) = [p for p in nodes.values() if p.get("compatible") == b"ramoops\0"]
    addr, size = struct.unpack(">QQ", zone["reg"])
    if not 0x40000000 <= addr < addr + size <= 0x40000000 + (memory << 20):
        raise ValueError("ramoops outside guest RAM")
    (work / "virt.dtb").write_bytes(build_fdt(tree(nodes)))
    return zone, matches[0].index


def extract_pstore(work, out, zone, *, at_init=False):
    base, size = struct.unpack(">QQ", zone["reg"])

    def prop(name):
        return int.from_bytes(zone.get(name + "-size", b""), "big")

    offset = base - 0x40000000 + size - sum(map(prop, ("devinfo", "pmsg", "ftrace", "console")))
    if offset < base - 0x40000000:
        raise ValueError("Invalid ramoops zone sizes")
    pmsg = b""
    with (work / "ram").open("rb") as ram:
        for name in ("console", "ftrace", "pmsg"):
            if prop(name):
                ram.seek(offset)
                offset += prop(name)
                if at_init and name != "pmsg":
                    continue
                signature, start, used = struct.unpack("<III", ram.read(12))
                if signature != 0x43474244 or not 0 < used <= prop(name) - 12 or start > used:
                    continue
                data = ram.read(used)
                data = data[start:] + data[:start]
                if name == "pmsg":
                    pmsg = data.split(b"\0", 1)[0]
                path = "init-pmsg" if at_init else name + "-ramoops-0"
                (out / path).write_bytes(data)
    return pmsg


def attach_disks(profile, pair, work, geo, ufs):
    disks = []
    for n in range(6):
        lun = f"lun{n}.qcow2"
        create = ["qemu-img", "create", "-q", "-f", "qcow2", "-F", "qcow2", "-b"]
        subprocess.run(create + [profile / lun, work / lun], check=True)
        disks.extend(["-drive", f"file=/runvm/{lun},format=qcow2,if=none,id=lu{n}"])
    for part in ("boot", "dtbo"):
        info = geo[part + "_a"]
        length = (pair / (part + ".img")).stat().st_size
        if not 0 < length <= info["size"] or length % 4096:
            raise ValueError(f"Wrong size for {part}_a")
        # The 7 OOS11 DTBO is 16 MiB in a 24 MiB virtual partition.
        commands = ["qemu-io", "-f", "qcow2"]
        if length < info["size"]:
            commands += ["-c", f"write -q -z {info['start'] + length} {info['size'] - length}"]
        commands += ["-c", f"write -q -s {part}.img {info['start']} {length}"]
        subprocess.run(commands + [work / f"lun{info['lun']}.qcow2"], check=True, cwd=pair)
    disks += [
        "-device",
        "ufs,id=u,serial=NEPTUNEQEMU,addr=01.0" if ufs else "virtio-scsi-device,id=u",
    ]
    # VirtIO SCSI inserts children at the head of its REPORT LUNS list.
    for n in range(6) if ufs else reversed(range(6)):
        dev = (
            f"ufs-lu,bus=u,drive=lu{n},lun={n}"
            if ufs
            else f"scsi-hd,drive=lu{n},bus=u.0,scsi-id=0,lun={n},logical_block_size=4096,physical_block_size=4096"
        )
        disks += ["-device", dev]
    return disks


def launch(profile, work, out, seconds, memory, cmdline, disks, zone):
    # fmt: off
    cmd = [
        "docker", "run", "--rm", "--pull=never", "--network=none", "--read-only",
        "--cap-drop=ALL", "--security-opt=no-new-privileges", "--tmpfs", "/tmp",
        "-v", f"{VM}:/vm:ro", "-v", f"{profile}:{profile}:ro", "-v", f"{work}:/runvm",
        "ubuntu:24.04", "timeout", "-k", "10", str(seconds),
        "/vm/runtime/ld-linux-x86-64.so.2", "--library-path", "/vm/runtime",
        "/vm/qemu-system-aarch64", "-machine", "virt-8.2,accel=tcg,memory-backend=mem",
        "-object", f"memory-backend-file,id=mem,size={memory}M,mem-path=/runvm/ram,share=on",
        "-cpu", "cortex-a76", "-smp", "4", "-m", str(memory),
        "-no-user-config", "-nodefaults", "-no-reboot", "-display", "none",
        "-monitor", "none", "-serial", "stdio", "-nic", "none",
        "-kernel", "/runvm/Image", "-initrd", "/runvm/initrd", "-dtb", "/runvm/virt.dtb",
        "-append", cmdline, *disks,
    ]
    # fmt: on
    handoff = b""
    with (
        (out / "serial.log").open("wb", buffering=8192) as log,
        (out / "qemu.log").open("wb") as err,
        subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=err) as result,
    ):
        for line in result.stdout:
            log.write(line)
            # Android logd can wrap the pmsg ring before the host timeout.
            if not handoff and b"] Run /init as init process" in line:
                handoff = extract_pstore(work, out, zone, at_init=True)
    if result.returncode not in (0, 124):
        raise RuntimeError((out / "qemu.log").read_text()[-1000:])
    return result.returncode == 124, handoff


def checkpoints(log, pmsg, geo):
    disks = [f"sd{letter}" for letter in "abcdef"]
    attached = re.findall(r"sd 0:0:0:(\d+): \[(sd[a-z]+)\] Attached SCSI disk", log)
    scans = re.findall(r"\] +(sd[a-z]+): (.*)", log)
    expected = {
        disk: [f"{disk}{i + 1}" for i in range(sum(p["lun"] == n for p in geo.values()))]
        for n, disk in enumerate(disks)
    }
    stamps = re.findall(r"\[\s*([0-9.]+)\] Run /init as init process", log)
    zygotes = log.count("init: starting service 'zygote'")
    return {
        "partitions": {disk: len(parts.split()) for disk, parts in scans},
        "lun_map_ok": sorted(attached) == [(str(n), disk) for n, disk in enumerate(disks)],
        "partitions_ok": len(scans) == len(disks)
        and {disk: parts.split() for disk, parts in scans} == expected,
        "init_count": len(stamps),
        "init_seconds": float(stamps[0]) if stamps else None,
        "system_mount": "VFS: Mounted root (" in log or ",target=/system,type=ext4)=0" in log,
        "vendor_mount": ",target=/vendor,type=ext4)=0" in log,
        "keymaster_wait": "wait_for_keymaster: Waiting for Keymaster device" in log,
        "ufs_done": bool(re.search(rb"< async \d+ ufshcd_async_scan", pmsg)),
        "async_done": b"STAGE async_done" in pmsg,
        "userspace": b"STAGE userspace_init" in pmsg,
        "first_stage": "init first stage started!" in log,
        "second_stage": "init second stage started!" in log,
        "selinux_enforcing": "enforcing=1 old_enforcing=0" in log,
        "vold": bool(re.search(r"vdc: Waited \d+ms for vold\b", log)),
        "qseecom_timeout": "wait for '/dev/qseecom' timed out" in log,
        "hwrng_failed": "HWRNG read failed" in log
        or "hwrng.read_exact in new" in log
        or "Failed to read from /dev/hw_random" in log,
        "vbmeta_digest_failed": "Failed to verify vbmeta digest" in log,
        "avb_status": re.findall(r"Returning avb_handle with status: (\w+)", log),
        "keystore_wait": "Waited one second for android.system.keystore2" in log,
        "surfaceflinger_abort": bool(
            re.search(r"Service 'surfaceflinger'.*received signal 6\b", log)
        ),
        "zygote": zygotes > 0,
        "zygote_starts": zygotes,
        "system_server": "system_server_start:" in log,
        "display_manager": "Starting com.android.server.display.DisplayManagerService" in log,
        "boot_completed": "init: processing action (sys.boot_completed=1)" in log
        or "PROP_sys.boot_completed=1" in log.splitlines(),
        "panic": "Kernel panic" in log,
        "fatal_reboot": "InitFatalReboot" in log or "reboot: Restarting system" in log,
    }


def failure(s):
    if s["panic"] or s["fatal_reboot"] or s["init_count"] != 1:
        return "Kernel boot or init handoff failed"
    if not s["lun_map_ok"] or not s["partitions_ok"]:
        return "Unexpected LUN mapping or partition sequence"
    if s["mode"] != "release" and not s["ufs_done"]:
        return "UFS scan did not finish in the saved boot trace"
    if not s["async_done"] or not s["userspace"]:
        return "Missing kernel handoff in pstore"
    if s["goal"] == "rcu":
        if s["host_time_limit"] or not s["idle"]["powerdown"] or not s["idle"]["all_queues_done"]:
            return "Incomplete RCU trace"
        expected = "missing" if s["mode"] == "rcu-control" else "End Start"
        states = s["idle"]["idle_state1_rcu"]
        if not states.get(expected) or set(states) - {expected, "resched"}:
            return "Unexpected RCU transitions for PSCI idle state 1"
        return None
    if not s["host_time_limit"]:
        return "The guest stopped before the monitoring deadline"
    for key in (
        "first_stage",
        "second_stage",
        "system_mount",
        "vendor_mount",
        "selinux_enforcing",
        "vold",
    ):
        if not s[key]:
            return f"Missing Android storage checkpoint: {key}"
    if s["goal"] == "android":
        if not s["boot_completed"]:
            return "Android did not report sys.boot_completed=1"
        if s["zygote_starts"] != 1 or s["surfaceflinger_abort"]:
            return "Unstable Android framework startup"
    return None


def run(args, out, work):
    profile = LAB / "profiles" / args.profile
    pair = (args.images or profile).resolve()
    raw_boot = (pair / "boot.img").read_bytes()
    boot = parse_boot_v2(raw_boot)
    dtbo = (pair / "dtbo.img").read_bytes()
    ufs = args.mode != "release"
    trace = args.mode.startswith("rcu")
    diag = profile / "diag.dtb" if args.profile == "ice-headless" else None
    memory = 4096 if diag else 2048
    zone, index = guest_dtb(work, boot, dtbo, args.profile, ufs, diag, memory)
    cmdline = (profile / "cmdline.txt").read_text().strip()
    if trace:
        cmdline = (
            "console=ttyAMA0 panic=-1 lpm_levels.sleep_disabled=1 rdinit=/init "
            "trace_event=power:cpu_idle,rcu:rcu_watching,rcu:rcu_invoke_callback,"
            "rcu:rcu_callback trace_buf_size=2048K"
        )
    image = "post.Image" if args.profile.endswith("12") else "ice.Image"
    if args.mode == "rcu-control":
        image = "without-fix.Image"
    if ufs:
        if args.images and not args.kernel:
            raise ValueError("Provide the matching VM --kernel for a custom UFS pair")
        shutil.copyfile(args.kernel or VM / image, work / "Image")
    else:
        kernel = (
            gzip.decompress(boot.kernel) if boot.kernel.startswith(b"\x1f\x8b") else boot.kernel
        )
        (work / "Image").write_bytes(kernel)
    with (work / "Image").open("rb") as kernel_file:
        if kernel_file.read(60)[56:] != b"ARMd":
            raise ValueError("Expected an uncompressed arm64 Image")
    (work / "initrd").write_bytes((VM / "trace.cpio").read_bytes() if trace else boot.ramdisk)
    (out / "cmdline.txt").write_text(cmdline + "\n")
    geo = json.loads((VM / "geometry.json").read_text())
    disks = attach_disks(profile, pair, work, geo, ufs)
    if not trace:
        # Keep the first virtio-mmio slot for the Android boot disk.
        disks += ["-device", "virtio-rng-device"]
    deadline, handoff = launch(profile, work, out, args.seconds, memory, cmdline, disks, zone)
    final = extract_pstore(work, out, zone)
    log = (out / "serial.log").read_text(errors="replace")
    summary = {
        "profile": args.profile,
        "mode": args.mode,
        "goal": "rcu" if trace else "android" if args.require_boot else "storage",
        "dtbo_index": index,
        "boot_sha256": hashlib.sha256(raw_boot).hexdigest(),
        "dtbo_sha256": hashlib.sha256(dtbo).hexdigest(),
        "kernel_sha256": hashlib.sha256((work / "Image").read_bytes()).hexdigest(),
        "host_time_limit": deadline,
        "handoff_in_final_pmsg": b"STAGE userspace_init" in final,
        **checkpoints(log, handoff or final, geo),
    }
    if trace:
        from idle import collect

        summary["idle"] = collect(log)
    summary["failure"] = failure(summary)
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary), flush=True)
    if summary["failure"]:
        raise SystemExit(summary["failure"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=["pro12", "pro11", "7-12", "7-11", "ice-headless"])
    parser.add_argument(
        "--mode", choices=["release", "ufs", "rcu-fixed", "rcu-control"], default="ufs"
    )
    parser.add_argument(
        "--images", type=Path, help="Directory with a matching boot.img and dtbo.img"
    )
    parser.add_argument("--kernel", type=Path, help="Separate PCI UFS test Image")
    parser.add_argument(
        "--require-boot", action="store_true", help="Require Android boot completion"
    )
    parser.add_argument(
        "--seconds", type=int, default=120, help="Host observation limit in seconds"
    )
    opt = parser.parse_args()
    if (
        opt.seconds < 1
        or (opt.kernel and opt.mode != "ufs")
        or (opt.mode.startswith("rcu") and opt.profile != "pro12")
    ):
        parser.error(
            "use a positive timeout, --kernel with ufs only, and RCU controls with pro12 only"
        )
    if opt.profile == "ice-headless" and (opt.mode != "ufs" or opt.images):
        parser.error("ice-headless is a dedicated diagnostic fixture")
    if opt.require_boot and (opt.mode.startswith("rcu") or opt.profile == "ice-headless"):
        parser.error("--require-boot needs a regular Android profile and kernel")
    os.umask(0o077)
    (LAB / "runs").mkdir(exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix=f"{opt.profile}-{opt.mode}-", dir=LAB / "runs"))
    print(output, flush=True)
    with tempfile.TemporaryDirectory(prefix="guest-", dir=output) as tmp:
        run(opt, output, Path(tmp))
