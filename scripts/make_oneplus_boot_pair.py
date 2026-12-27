#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and verify OnePlus 7 and 7 Pro Boot Header v2 + identity DTBO pair."""
from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
from enum import Enum
import gzip
import hashlib
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from typing import Iterable, Sequence
import zlib

AK3_DIR = Path(__file__).resolve().with_name("AnyKernel3")
ABL_LAYOUT = dict(
    line.split("=", 1) for line in (AK3_DIR / "oneplus-sm8150-abl-layout").read_text().splitlines()
)
MAX_ARM64_IMAGE_SIZE = int(ABL_LAYOUT["MAX_ARM64_IMAGE_SIZE"], 16)
ABL_EFI_RESERVATION_LIMIT = int(ABL_LAYOUT["OOS11_EFI_RESERVATION_LIMIT"], 16)
ABL_KERNEL_LOAD_OFFSET = int(ABL_LAYOUT["OOS11_KERNEL_LOAD_OFFSET"], 16)
ABL_DTB_MARGIN = int(ABL_LAYOUT["OOS11_DTB_MARGIN"], 16)

BOOT_MAGIC = b"ANDROID!"
BOOT_HEADER_V2_SIZE = 1660
DEFAULT_PAGE_SIZE = 4096
DEFAULT_BOOT_PARTITION_SIZE = 100_663_296  # 96 MiB
MAX_DTBO_PARTITION_SIZE = 0x01800000       # 24 MiB ABL limit
DEFAULT_DTBO_PARTITION_SIZE = MAX_DTBO_PARTITION_SIZE
AVB_FOOTER = struct.Struct(">4s2I3Q28x")

DTBO_TABLE_MAGIC = 0xD7B7AB1E
DTBO_HEADER_SIZE = 32
DTBO_ENTRY_SIZE = 32
DTBO_HEADER_VERSION = 0
DTBO_ZERO_ENTRY_META = (0, 0, 0, 0, 0, 0)
H41_DTBO_COUNT = int(ABL_LAYOUT["H41_DTBO_COUNT"])
STOCK_DTBO_COUNTS = frozenset({10, 11, H41_DTBO_COUNT})
ONEPLUS_PROJECTS = AK3_DIR / "oneplus-projects"
ONEPLUS_PROJECT_IDS = frozenset(int(pid) for pid in ONEPLUS_PROJECTS.read_text().split())
TARGET_PROJECTS = {"guacamole": ONEPLUS_PROJECT_IDS, "guacamoleb": frozenset({18857})}
# Stock recovery exposes the platform name. Its base build identifies
# the board, independently of the regional ODM's ro.separate.soft.
OOS12_BASE = {"guacamole": "18815", "guacamoleb": "18855"}
TARGET_DEVICES = {
    "guacamole": ("OnePlus7Pro", "guacamole", "OnePlus7ProTMO", "guacamolet"),
    "guacamoleb": ("OnePlus7", "guacamoleb"),
}

FDT_MAGIC = 0xD00DFEED
FDT_BEGIN_NODE = 1
FDT_END_NODE = 2
FDT_PROP = 3
FDT_NOP = 4
FDT_END = 9
FDT_VERSION = 17
FDT_LAST_COMP_VERSION = 16

SELECTOR_PROPS = (
    "model",
    "compatible",
    "qcom,msm-id",
    "qcom,board-id",
    "qcom,pmic-id",
    "oplus,dtsi_no",
    "oplus,pcb_range",
    "oem,project-id",
    "oem,hw-id",
    "oem,project-codename",
)
OVERLAY_PASSTHROUGH_PROPS = (
    "qcom,board-id",
    "oplus,dtsi_no",
    "oplus,pcb_range",
    "oem,project-id",
    "oem,hw-id",
)
REQUIRED_NATIVE_DTB_NODES = (
    "/__symbols__",
    "/chosen",
    "/chosen/framebuffer@9c000000",
    "/firmware/android/vbmeta",
    "/reserved-memory",
    "/soc",
    "/soc/ufshc@1d84000",
)
# ABL sets one status per part. Use only hardware reached by its SM8150 table.
ONEPLUS_PARTIAL_GOODS = {
    "qcom,kgsl-3d0": ("gpu", "gmu", "adreno_smmu", "gpucc"),
    "qcom,vidc": ("venus", "videocc"),
    # The addressless CCI lookup selects only the first controller.
    "qcom,cam-req-mgr": (
        "camss", "cci0", "cam_fd", "cam_jpeg", "cam_icp", "cam_lrme", "camcc",
    ),
    "qcom,mdss_mdp": ("mdss", "dispcc"),
    "qcom,lpass": ("remoteproc_adsp",),
    "qcom,turing": ("remoteproc_cdsp",),
    "qcom,ssc": ("remoteproc_slpi",),
}
PART_TARGETS = "oneplus,partial-goods"
PRESERVED_DTB_SUBTREES = (
    "/soc",
    "/chosen",
    "/firmware/android/vbmeta",
    "/reserved-memory",
)

GZIP_MAGIC = b"\x1f\x8b"
LZ4_LEGACY_MAGIC = b"\x02\x21\x4c\x18"
LZ4_FRAME_MAGIC = b"\x04\x22\x4d\x18"

SELINUX_FIRMWARE_LOAD_RULES = (
    "(allow kernel file_type (system (firmware_load)))",
    "(allow kernel self (system (firmware_load)))",
    "(allow ueventd file_type (system (firmware_load)))",
    "(allow ueventd self (system (firmware_load)))",
)
SELINUX_CIL_TARGETS = frozenset({
    "userdebug_plat_sepolicy.cil",
    "debug_ramdisk/userdebug_plat_sepolicy.cil",
})
FORBIDDEN_CREATED_PATHS = frozenset({
    "adb_debug.prop",
    "debug_ramdisk/adb_debug.prop",
})
CLASS_SYSTEM_RE = re.compile(r"\(class\s+system\s+\(([^)]*)\)\)")

CPIO_NEWC_MAGIC = b"070701"
CPIO_HEADER_LEN = 110
CPIO_TRAILER_NAME = b"TRAILER!!!"


class RamdiskFormat(Enum):
    GZIP = "gzip"
    LZ4_LEGACY = "lz4_legacy"
    LZ4_FRAME = "lz4"
    RAW_CPIO = "raw_cpio"


class RamdiskPatchStatus(Enum):
    PRESERVED_USER_RAMDISK = "preserved_user_ramdisk"
    ALREADY_PATCHED = "already_patched"
    PATCHED_CIL = "patched_cil"


@dataclass(frozen=True)
class FdtNode:
    name: str
    properties: tuple[tuple[str, bytes], ...]
    children: tuple[FdtNode, ...] = ()


# OxygenOS mounts vendor and odm from the verified system root.
OOS12_FSTAB = FdtNode(
    "fstab",
    (("compatible", b"android,fstab\0"),),
    tuple(
        FdtNode(part, (
            ("compatible", f"android,{part}\0".encode()),
            ("dev", f"/dev/block/platform/soc/1d84000.ufshc/by-name/{part}\0".encode()),
            ("type", b"ext4\0"),
            ("mnt_flags", b"ro,barrier=1,discard\0"),
            ("fsmgr_flags", flags),
            ("status", b"okay\0"),
        ))
        for part, flags in (("vendor", b"wait,slotselect,avb\0"), ("odm", b"wait,slotselect\0"))
    ),
)


# Older two-partition ROMs also use the system root, with no ODM mount.
VENDOR_FSTAB = replace(
    OOS12_FSTAB, children=tuple(n for n in OOS12_FSTAB.children if n.name == "vendor")
)


@dataclass(frozen=True)
class DtboBoardSpec:
    model: str
    compatible: tuple[str, ...]
    board_id: tuple[int, ...]
    dtsi_no: tuple[int, ...]
    pcb_range: tuple[int, int]
    entry_meta: tuple[int, int, int, int, int, int] = DTBO_ZERO_ENTRY_META


@dataclass(frozen=True)
class DtboEntryRecord:
    index: int
    entry_meta: tuple[int, int, int, int, int, int]
    root_props: dict[str, bytes]
    payload: bytes


@dataclass(frozen=True)
class BootImageV2:
    header: bytes
    page_size: int
    kernel: bytes
    ramdisk: bytes
    second: bytes
    recovery_dtbo: bytes
    dtb: bytes
    dtb_addr: int

    @property
    def parts(self) -> tuple[bytes, bytes, bytes, bytes, bytes]:
        return (self.kernel, self.ramdisk, self.second, self.recovery_dtbo, self.dtb)


@dataclass(frozen=True)
class CpioEntry:
    header: bytes
    name: bytes
    data: bytes

    @property
    def normalized_path(self) -> str:
        raw = self.name.decode("utf-8", errors="surrogateescape")
        while raw.startswith("./"):
            raw = raw[2:]
        return raw.lstrip("/")


@dataclass(frozen=True)
class RamdiskPatchResult:
    ramdisk: bytes
    ramdisk_format: RamdiskFormat
    status: RamdiskPatchStatus
    patched_paths: tuple[str, ...]
    has_force_debuggable: bool
    has_adb_debug_prop: bool


# Only stock selectors for the requested board are needed without a donor.
STOCK_SM8150_DTBO_ENTRIES: tuple[DtboBoardSpec, ...] = (
    DtboBoardSpec(
        "Qualcomm Technologies, Inc. SM8150 MTP 18821",
        ("qcom,sm8150-mtp", "qcom,sm8150", "qcom,mtp"),
        (8, 0),
        (18821,),
        (0, 55),
    ),
    DtboBoardSpec(
        "Qualcomm Technologies, Inc. SM8150 MTP 18857",
        ("qcom,sm8150-mtp", "qcom,sm8150", "qcom,mtp"),
        (8, 0),
        (18857,),
        (12, 55),
    ),
    DtboBoardSpec(
        "Qualcomm Technologies, Inc. SM8150 MTP 18831",
        ("qcom,sm8150-mtp", "qcom,sm8150", "qcom,mtp"),
        (8, 0),
        (18831,),
        (0, 55),
    ),
)


def align_up(value: int, alignment: int) -> int:
    return (value + alignment - 1) // alignment * alignment


def encode_u32_cells(values: Sequence[int]) -> bytes:
    return struct.pack(f">{len(values)}I", *values)


def decode_u32_cells(raw: bytes | None) -> list[int]:
    if not raw:
        return []
    if len(raw) % 4 != 0:
        raise ValueError(f"FDT cell property length {len(raw)} is not a multiple of 4")
    return list(struct.unpack(f">{len(raw) // 4}I", raw))


def encode_stringlist(values: Sequence[str]) -> bytes:
    return b"".join(item.encode("ascii") + b"\0" for item in values)


def decode_stringlist(raw: bytes | None) -> list[str]:
    if not raw:
        return []
    return [part.decode("ascii") for part in raw.split(b"\0") if part]


def parse_fdt_nodes(blob: bytes) -> dict[str, dict[str, bytes]]:
    if len(blob) < 40:
        raise ValueError(f"Truncated FDT blob ({len(blob)} bytes)")
    (
        magic,
        totalsize,
        off_struct,
        off_strings,
        _off_rsvmap,
        _version,
        _last_comp,
        _boot_cpuid,
        size_strings,
        size_struct,
    ) = struct.unpack_from(">10I", blob, 0)
    if magic != FDT_MAGIC:
        raise ValueError(f"Invalid FDT magic 0x{magic:08x}")
    if totalsize > len(blob):
        raise ValueError(f"FDT totalsize {totalsize} exceeds buffer length {len(blob)}")
    if off_struct + size_struct > totalsize or off_strings + size_strings > totalsize:
        raise ValueError("FDT section offsets exceed totalsize")

    pos = off_struct
    end_struct = off_struct + size_struct
    nodes: dict[str, dict[str, bytes]] = {}
    stack: list[str] = []
    path_stack: list[str] = []

    while pos < end_struct:
        (token,) = struct.unpack_from(">I", blob, pos)
        pos += 4
        if token == FDT_BEGIN_NODE:
            nul = blob.index(b"\0", pos)
            node_name = blob[pos:nul].decode("ascii")
            pos = align_up(nul + 1, 4)
            stack.append(node_name)
            path = "/" + "/".join(seg for seg in stack if seg)
            path_stack.append(path)
            nodes.setdefault(path, {})
        elif token == FDT_END_NODE:
            if not stack:
                raise ValueError("Malformed FDT: unmatched FDT_END_NODE")
            stack.pop()
            path_stack.pop()
        elif token == FDT_PROP:
            prop_len, name_off = struct.unpack_from(">II", blob, pos)
            pos += 8
            prop_val = blob[pos : pos + prop_len]
            pos = align_up(pos + prop_len, 4)
            if not path_stack:
                raise ValueError("Malformed FDT: FDT_PROP outside node")
            str_start = off_strings + name_off
            str_end = blob.index(b"\0", str_start)
            prop_name = blob[str_start:str_end].decode("ascii")
            nodes[path_stack[-1]][prop_name] = prop_val
        elif token == FDT_NOP:
            continue
        elif token == FDT_END:
            break
        else:
            raise ValueError(f"Unknown FDT token 0x{token:08x} at offset {pos - 4}")

    return nodes


def parse_fdt(blob: bytes) -> tuple[dict[str, bytes], set[str]]:
    nodes = parse_fdt_nodes(blob)
    return nodes.get("/", {}), set(nodes.keys())


def build_fdt(root: FdtNode) -> bytes:
    strings = bytearray()
    string_offsets: dict[str, int] = {}

    def intern_string(name: str) -> int:
        offset = string_offsets.get(name)
        if offset is None:
            offset = len(strings)
            string_offsets[name] = offset
            strings.extend(name.encode("ascii") + b"\0")
        return offset

    dt_struct = bytearray()

    def emit(node: FdtNode) -> None:
        dt_struct.extend(struct.pack(">I", FDT_BEGIN_NODE))
        name_bytes = node.name.encode("ascii") + b"\0"
        dt_struct.extend(name_bytes)
        dt_struct.extend(bytes((-len(name_bytes)) % 4))

        for prop_name, prop_val in node.properties:
            name_off = intern_string(prop_name)
            dt_struct.extend(struct.pack(">III", FDT_PROP, len(prop_val), name_off))
            dt_struct.extend(prop_val)
            dt_struct.extend(bytes((-len(prop_val)) % 4))

        for child in node.children:
            emit(child)

        dt_struct.extend(struct.pack(">I", FDT_END_NODE))

    emit(root)
    dt_struct.extend(struct.pack(">I", FDT_END))

    off_rsvmap = 40
    rsvmap = bytes(16)
    off_struct = off_rsvmap + len(rsvmap)
    off_strings = off_struct + len(dt_struct)
    unpadded_total = off_strings + len(strings)
    pad_len = (-unpadded_total) % 8
    totalsize = unpadded_total + pad_len

    header = struct.pack(
        ">10I",
        FDT_MAGIC,
        totalsize,
        off_struct,
        off_strings,
        off_rsvmap,
        FDT_VERSION,
        FDT_LAST_COMP_VERSION,
        0,
        len(strings),
        len(dt_struct),
    )
    return bytes(header + rsvmap + dt_struct + strings + bytes(pad_len))


def verify_arm64_image_pair(image_path: Path, image_gz_path: Path) -> tuple[bytes, bytes, int]:
    raw_image = image_path.read_bytes()
    if len(raw_image) < 64:
        raise ValueError(f"Truncated ARM64 Image ({len(raw_image)} bytes): {image_path}")
    if raw_image[56:60] != b"ARMd":
        raise ValueError(f"Invalid ARM64 Image magic {raw_image[56:60]!r}: {image_path}")

    (hdr_image_size,) = struct.unpack_from("<Q", raw_image, 16)
    if hdr_image_size == 0 or hdr_image_size >= MAX_ARM64_IMAGE_SIZE:
        raise ValueError(
            f"ABL hdr.image_size guard tripped: 0x{hdr_image_size:08x} "
            f"({hdr_image_size} bytes) >= limit 0x{MAX_ARM64_IMAGE_SIZE:08x} "
            f"({MAX_ARM64_IMAGE_SIZE} bytes)"
        )
    if len(raw_image) >= MAX_ARM64_IMAGE_SIZE:
        raise ValueError(
            f"Raw Image size 0x{len(raw_image):08x} >= limit 0x{MAX_ARM64_IMAGE_SIZE:08x}"
        )

    image_gz = image_gz_path.read_bytes()
    if not image_gz.startswith(b"\x1f\x8b"):
        raise ValueError(f"Image.gz does not start with gzip magic: {image_gz_path}")

    decompressor = zlib.decompressobj(16 + zlib.MAX_WBITS)
    decompressed = decompressor.decompress(image_gz) + decompressor.flush()
    if decompressor.unused_data:
        raise ValueError(
            f"Refusing Image.gz with {len(decompressor.unused_data)} trailing bytes "
            f"(possible concatenated Image.gz-dtb): {image_gz_path}"
        )
    if decompressed != raw_image:
        raise ValueError(
            f"Decompressed Image.gz ({len(decompressed)} bytes) does not match "
            f"uncompressed Image ({len(raw_image)} bytes)"
        )
    return raw_image, image_gz, hdr_image_size


def verify_native_oneplus_dtb(
    dtb_bytes: bytes, target: str = "guacamole"
) -> dict[str, bytes]:
    root_props, paths = parse_fdt(dtb_bytes)
    missing_nodes = [node for node in REQUIRED_NATIVE_DTB_NODES if node not in paths]
    if missing_nodes:
        raise ValueError(f"Native OnePlus DTB missing required nodes: {', '.join(missing_nodes)}")

    compat = decode_stringlist(root_props.get("compatible"))
    expected = [f"oneplus,{target}", "oneplus,sm8150", "qcom,sm8150"]
    legacy = target == "guacamole" and compat == ["oneplus,guacamole", "qcom,sm8150"]
    if compat != expected and not legacy:
        raise ValueError(f"Unexpected native DTB compatible list: {compat!r}")

    msm_id = decode_u32_cells(root_props.get("qcom,msm-id"))
    if msm_id[:2] != [339, 0x20000]:
        raise ValueError(f"Unexpected native DTB qcom,msm-id: {msm_id!r}")

    board = decode_u32_cells(root_props.get("qcom,board-id"))
    if "model" not in root_props or board != [8, 0]:
        raise ValueError(f"Unexpected {target} DTB model or board ID: {board!r}")
    project = decode_u32_cells(root_props.get("oplus,dtsi_no"))
    if project != [min(TARGET_PROJECTS[target])]:
        raise ValueError(f"Unexpected {target} DTB oplus,dtsi_no: {project!r}")
    if "/firmware/android/fstab" in paths:
        raise ValueError("The OOS12 base DTB must defer fstab selection to DTBO")

    return root_props


def legacy_boot_id(parts: Sequence[bytes]) -> bytes:
    sha1 = hashlib.sha1()
    for part in parts:
        sha1.update(part)
        sha1.update(struct.pack("<I", len(part)))
    return sha1.digest() + bytes(12)


def parse_boot_v2(image: bytes) -> BootImageV2:
    if len(image) < DEFAULT_PAGE_SIZE or image[:8] != BOOT_MAGIC:
        raise ValueError("Input boot image does not start with ANDROID! magic")

    kernel_sz, _k_addr, ramdisk_sz, _r_addr, second_sz = struct.unpack_from("<5I", image, 8)
    page_size, hdr_ver = struct.unpack_from("<II", image, 36)
    if hdr_ver != 2:
        raise ValueError(f"Expected Boot Header v2, got header_version={hdr_ver}")
    if page_size != DEFAULT_PAGE_SIZE:
        raise ValueError(f"Expected page_size={DEFAULT_PAGE_SIZE}, got {page_size}")

    rec_dtbo_sz, rec_dtbo_off, hdr_sz, dtb_sz, dtb_addr = struct.unpack_from("<IQIIQ", image, 1632)
    if hdr_sz != BOOT_HEADER_V2_SIZE:
        raise ValueError(f"Unexpected Boot Header v2 header_size={hdr_sz}")
    if dtb_sz == 0:
        raise ValueError("Stock Boot Header v2 image has empty standalone DTB section")
    if rec_dtbo_sz and rec_dtbo_off != page_size + sum(
        align_up(size, page_size) for size in (kernel_sz, ramdisk_sz, second_sz)
    ):
        raise ValueError("Invalid Boot Header v2 recovery DTBO offset")

    offset = page_size
    sections: list[bytes] = []
    for size in (kernel_sz, ramdisk_sz, second_sz, rec_dtbo_sz, dtb_sz):
        end = offset + size
        if end > len(image):
            raise ValueError(f"Boot image truncated reading section at offset {offset} size {size}")
        sections.append(image[offset:end])
        offset += align_up(size, page_size)

    return BootImageV2(
        header=image[:page_size],
        page_size=page_size,
        kernel=sections[0],
        ramdisk=sections[1],
        second=sections[2],
        recovery_dtbo=sections[3],
        dtb=sections[4],
        dtb_addr=dtb_addr,
    )


def repack_boot_v2(stock: BootImageV2, kernel_payload: bytes, ramdisk_gz: bytes, dtb: bytes) -> bytes:
    page_size = stock.page_size
    new_parts = (kernel_payload, ramdisk_gz, stock.second, stock.recovery_dtbo, dtb)
    header = bytearray(stock.header)
    struct.pack_into("<I", header, 8, len(new_parts[0]))
    struct.pack_into("<I", header, 16, len(new_parts[1]))
    struct.pack_into("<I", header, 24, len(new_parts[2]))
    struct.pack_into("<I", header, 1632, len(new_parts[3]))
    if len(new_parts[3]) > 0:
        rec_off = (
            page_size
            + align_up(len(new_parts[0]), page_size)
            + align_up(len(new_parts[1]), page_size)
            + align_up(len(new_parts[2]), page_size)
        )
        struct.pack_into("<Q", header, 1636, rec_off)
    else:
        struct.pack_into("<Q", header, 1636, 0)
    struct.pack_into("<I", header, 1648, len(new_parts[4]))
    header[576:608] = legacy_boot_id(new_parts)

    mutable_offsets = (
        set(range(8, 12))
        | set(range(16, 20))
        | set(range(24, 28))
        | set(range(576, 608))
        | set(range(1632, 1644))
        | set(range(1648, 1652))
    )
    for idx in range(page_size):
        if idx not in mutable_offsets and header[idx] != stock.header[idx]:
            raise AssertionError(f"Unexpected Boot Header v2 mutation at offset {idx}")

    packed = bytearray(header)
    for part in new_parts:
        packed.extend(part)
        packed.extend(bytes((-len(part)) % page_size))

    reparsed = parse_boot_v2(bytes(packed))
    if reparsed.parts != new_parts:
        raise AssertionError("Repacked Boot Header v2 failed section round-trip verification")
    if reparsed.dtb_addr != stock.dtb_addr:
        raise AssertionError("Repacked Boot Header v2 altered dtb_addr")
    return bytes(packed)


def parse_cpio_newc(stream: bytes) -> tuple[list[CpioEntry], bytes]:
    entries: list[CpioEntry] = []
    pos = 0
    total = len(stream)
    while pos + CPIO_HEADER_LEN <= total:
        magic = stream[pos : pos + 6]
        if magic != CPIO_NEWC_MAGIC:
            raise ValueError(f"Unsupported CPIO entry magic {magic!r} at offset {pos}")
        header = stream[pos : pos + CPIO_HEADER_LEN]
        filesize = int(header[54:62], 16)
        namesize = int(header[94:102], 16)
        name_start = pos + CPIO_HEADER_LEN
        name_end = name_start + namesize
        if name_end > total:
            raise ValueError(f"Truncated CPIO filename at offset {pos}")
        raw_name = stream[name_start : name_end - 1]
        data_start = align_up(name_end, 4)
        data_end = data_start + filesize
        if data_end > total:
            raise ValueError(f"Truncated CPIO file payload for {raw_name!r}")
        data = stream[data_start:data_end]
        pos = align_up(data_end, 4)
        entries.append(CpioEntry(header=header, name=raw_name, data=data))
        if raw_name == CPIO_TRAILER_NAME:
            return entries, stream[pos:]
    raise ValueError("CPIO archive missing TRAILER!!! record")


def serialize_cpio_newc(entries: Sequence[CpioEntry], trailing: bytes) -> bytes:
    out = bytearray()
    for entry in entries:
        header = bytearray(entry.header)
        header[54:62] = f"{len(entry.data):08x}".encode("ascii")
        name_with_nul = entry.name + b"\0"
        header[94:102] = f"{len(name_with_nul):08x}".encode("ascii")
        out.extend(header)
        out.extend(name_with_nul)
        out.extend(bytes((-len(out)) % 4))
        out.extend(entry.data)
        out.extend(bytes((-len(out)) % 4))
    out.extend(trailing)
    return bytes(out)


def make_cpio_regular_entry(name: bytes, data: bytes, ino: int, mode: int = 0o100644) -> CpioEntry:
    namesize = len(name) + 1
    header = (
        f"070701"
        f"{ino:08x}"
        f"{mode:08x}"
        f"{0:08x}"
        f"{0:08x}"
        f"{1:08x}"
        f"{0:08x}"
        f"{len(data):08x}"
        f"{0:08x}"
        f"{0:08x}"
        f"{0:08x}"
        f"{0:08x}"
        f"{namesize:08x}"
        f"{0:08x}"
    ).encode("ascii")
    return CpioEntry(header=header, name=name, data=data)


def extract_plat_sepolicy_cil(
    plat_cil_path: Path | None,
    system_image: Path | None,
) -> bytes | None:
    if plat_cil_path is not None:
        raw = plat_cil_path.read_bytes()
        if not raw:
            raise ValueError(f"Empty plat_sepolicy.cil: {plat_cil_path}")
        return raw
    if system_image is not None:
        proc = subprocess.run(
            ["debugfs", "-R", "cat system/etc/selinux/plat_sepolicy.cil", str(system_image)],
            capture_output=True,
        )
        if proc.returncode != 0 or not proc.stdout:
            raise RuntimeError(
                f"Failed to extract system/etc/selinux/plat_sepolicy.cil from {system_image}: "
                f"{proc.stderr.decode('utf-8', errors='replace').strip()}"
            )
        return proc.stdout
    return None


def patch_cil_content(raw_bytes: bytes) -> tuple[bytes, bool]:
    text = raw_bytes.decode("utf-8")
    changed = False

    def _add_firmware_load_perm(match: re.Match[str]) -> str:
        nonlocal changed
        perms = match.group(1).split()
        if "firmware_load" in perms:
            return match.group(0)
        changed = True
        return f"(class system ({' '.join(perms)} firmware_load ))"

    text = CLASS_SYSTEM_RE.sub(_add_firmware_load_perm, text, count=1)

    existing_lines = {line.strip() for line in text.splitlines()}
    missing = [rule for rule in SELINUX_FIRMWARE_LOAD_RULES if rule not in existing_lines]
    if missing:
        suffix = "\n".join(missing) + "\n"
        if text and not text.endswith("\n"):
            text = text + "\n"
        text = text + suffix
        changed = True

    if not changed:
        return raw_bytes, False
    return text.encode("utf-8"), True


def detect_ramdisk_format(ramdisk: bytes) -> RamdiskFormat:
    if ramdisk.startswith(GZIP_MAGIC):
        return RamdiskFormat.GZIP
    if ramdisk.startswith(LZ4_LEGACY_MAGIC):
        return RamdiskFormat.LZ4_LEGACY
    if ramdisk.startswith(LZ4_FRAME_MAGIC):
        return RamdiskFormat.LZ4_FRAME
    if ramdisk.startswith(CPIO_NEWC_MAGIC):
        return RamdiskFormat.RAW_CPIO
    raise ValueError(f"Unsupported ramdisk compression magic: {ramdisk[:4].hex()}")


def decompress_ramdisk(ramdisk: bytes, fmt: RamdiskFormat) -> bytes:
    if fmt is RamdiskFormat.GZIP:
        return gzip.decompress(ramdisk)
    if fmt in (RamdiskFormat.LZ4_LEGACY, RamdiskFormat.LZ4_FRAME):
        proc = subprocess.run(["lz4", "-dc"], input=ramdisk, capture_output=True)
        if proc.returncode != 0:
            raise RuntimeError(
                f"Failed to decompress {fmt.value} ramdisk: "
                f"{proc.stderr.decode('utf-8', errors='replace').strip()}"
            )
        return proc.stdout
    if fmt is RamdiskFormat.RAW_CPIO:
        return ramdisk
    raise ValueError(f"Unsupported ramdisk format: {fmt}")


def compress_ramdisk(cpio_stream: bytes, fmt: RamdiskFormat) -> bytes:
    if fmt is RamdiskFormat.GZIP:
        return gzip.compress(cpio_stream, compresslevel=9, mtime=0)
    if fmt is RamdiskFormat.LZ4_LEGACY:
        proc = subprocess.run(["lz4", "-l", "-9", "-c"], input=cpio_stream, capture_output=True)
        if proc.returncode != 0:
            raise RuntimeError(
                f"Failed to compress lz4_legacy ramdisk: "
                f"{proc.stderr.decode('utf-8', errors='replace').strip()}"
            )
        return proc.stdout
    if fmt is RamdiskFormat.LZ4_FRAME:
        proc = subprocess.run(["lz4", "-9", "-c"], input=cpio_stream, capture_output=True)
        if proc.returncode != 0:
            raise RuntimeError(
                f"Failed to compress lz4 ramdisk: "
                f"{proc.stderr.decode('utf-8', errors='replace').strip()}"
            )
        return proc.stdout
    if fmt is RamdiskFormat.RAW_CPIO:
        return cpio_stream
    raise ValueError(f"Unsupported ramdisk format: {fmt}")


def patch_ramdisk_sepolicy(
    ramdisk: bytes,
    seed_plat_cil: bytes | None = None,
) -> RamdiskPatchResult:
    fmt = detect_ramdisk_format(ramdisk)
    if fmt in (RamdiskFormat.LZ4_LEGACY, RamdiskFormat.LZ4_FRAME) and shutil.which("lz4") is None:
        if seed_plat_cil is None:
            return RamdiskPatchResult(
                ramdisk=ramdisk,
                ramdisk_format=fmt,
                status=RamdiskPatchStatus.PRESERVED_USER_RAMDISK,
                patched_paths=(),
                has_force_debuggable=False,
                has_adb_debug_prop=False,
            )
        raise RuntimeError(f"lz4 binary is required to patch {fmt.value} ramdisk")

    cpio_stream = decompress_ramdisk(ramdisk, fmt)
    entries, trailing = parse_cpio_newc(cpio_stream)

    entry_paths = {entry.normalized_path for entry in entries}
    has_force_debuggable = "force_debuggable" in entry_paths
    has_adb_debug_prop = bool({"adb_debug.prop", "debug_ramdisk/adb_debug.prop"} & entry_paths)

    cil_indices = [
        idx
        for idx, entry in enumerate(entries)
        if entry.normalized_path in SELINUX_CIL_TARGETS and len(entry.data) > 0
    ]
    updated_entries = list(entries)
    changed_paths: list[str] = []
    allowed_created: set[str] = set()

    if not cil_indices:
        if seed_plat_cil is None:
            return RamdiskPatchResult(
                ramdisk=ramdisk,
                ramdisk_format=fmt,
                status=RamdiskPatchStatus.PRESERVED_USER_RAMDISK,
                patched_paths=(),
                has_force_debuggable=has_force_debuggable,
                has_adb_debug_prop=has_adb_debug_prop,
            )
        patched_cil, _ = patch_cil_content(seed_plat_cil)
        trailer_idx = len(updated_entries) - 1
        if updated_entries[trailer_idx].name != CPIO_TRAILER_NAME:
            raise AssertionError("CPIO trailer record is not at end of archive")
        next_ino = max((int(e.header[6:14], 16) for e in updated_entries), default=1) + 1
        new_items: list[CpioEntry] = [
            make_cpio_regular_entry(b"userdebug_plat_sepolicy.cil", patched_cil, next_ino)
        ]
        allowed_created.add("userdebug_plat_sepolicy.cil")
        changed_paths.append("userdebug_plat_sepolicy.cil")
        if not has_force_debuggable:
            new_items.append(make_cpio_regular_entry(b"force_debuggable", b"", next_ino + 1))
            allowed_created.add("force_debuggable")
            has_force_debuggable = True
        updated_entries[trailer_idx:trailer_idx] = new_items
    else:
        for idx in cil_indices:
            entry = entries[idx]
            new_data, changed = patch_cil_content(entry.data)
            if changed:
                updated_entries[idx] = CpioEntry(header=entry.header, name=entry.name, data=new_data)
                changed_paths.append(entry.normalized_path)

        if not changed_paths:
            return RamdiskPatchResult(
                ramdisk=ramdisk,
                ramdisk_format=fmt,
                status=RamdiskPatchStatus.ALREADY_PATCHED,
                patched_paths=tuple(entries[idx].normalized_path for idx in cil_indices),
                has_force_debuggable=has_force_debuggable,
                has_adb_debug_prop=has_adb_debug_prop,
            )

    new_paths = {entry.normalized_path for entry in updated_entries}
    created_paths = new_paths - entry_paths
    if created_paths & FORBIDDEN_CREATED_PATHS or (created_paths - allowed_created):
        raise AssertionError(f"Ramdisk patch unexpectedly created entries: {sorted(created_paths)}")

    repacked_cpio = serialize_cpio_newc(updated_entries, trailing)
    repacked_ramdisk = compress_ramdisk(repacked_cpio, fmt)

    # Round-trip check every patched CIL entry.
    checked_entries, _ = parse_cpio_newc(decompress_ramdisk(repacked_ramdisk, fmt))
    checked_map = {entry.normalized_path: entry.data for entry in checked_entries}
    for path in changed_paths:
        text = checked_map[path].decode("utf-8")
        lines = {line.strip() for line in text.splitlines()}
        class_match = CLASS_SYSTEM_RE.search(text)
        if class_match is not None and "firmware_load" not in class_match.group(1).split():
            raise AssertionError(f"Missing firmware_load in class system after patching {path}")
        for rule in SELINUX_FIRMWARE_LOAD_RULES:
            if rule not in lines:
                raise AssertionError(f"Missing SELinux rule {rule!r} after patching {path}")

    return RamdiskPatchResult(
        ramdisk=repacked_ramdisk,
        ramdisk_format=fmt,
        status=RamdiskPatchStatus.PATCHED_CIL,
        patched_paths=tuple(changed_paths),
        has_force_debuggable=has_force_debuggable,
        has_adb_debug_prop=has_adb_debug_prop,
    )


def parse_dtbo_table(raw: bytes) -> tuple[tuple[int, ...], list[DtboEntryRecord]]:
    if len(raw) < DTBO_HEADER_SIZE:
        raise ValueError(f"Truncated DTBO image ({len(raw)} bytes)")
    header = struct.unpack_from(">8I", raw, 0)
    magic, total_size, hdr_size, entry_size, count, table_off, _page_size, _version = header
    if magic != DTBO_TABLE_MAGIC:
        raise ValueError(f"Invalid DTBO table magic 0x{magic:08x}")
    if hdr_size != DTBO_HEADER_SIZE or entry_size != DTBO_ENTRY_SIZE or table_off != DTBO_HEADER_SIZE:
        raise ValueError(f"Unexpected DTBO header layout: {header}")
    if total_size > len(raw):
        raise ValueError(f"DTBO total_size {total_size} exceeds file length {len(raw)}")

    records: list[DtboEntryRecord] = []
    for index in range(count):
        off = table_off + index * entry_size
        size, start, id_, rev, c0, c1, c2, c3 = struct.unpack_from(">8I", raw, off)
        if start + size > total_size:
            raise ValueError(f"DTBO entry {index} exceeds table bounds")
        payload = raw[start : start + size]
        root_props, _ = parse_fdt(payload)
        records.append(
            DtboEntryRecord(
                index=index,
                entry_meta=(id_, rev, c0, c1, c2, c3),
                root_props=root_props,
                payload=payload,
            )
        )
    return header, records


def stock_dtbo_partition_size(raw: bytes, table_size: int) -> int:
    footer_offset = len(raw) - AVB_FOOTER.size
    if raw[footer_offset : footer_offset + 4] != b"AVBf":
        return DEFAULT_DTBO_PARTITION_SIZE

    _, major, _, image_size, vbmeta_offset, vbmeta_size = AVB_FOOTER.unpack_from(
        raw, footer_offset
    )
    if (
        major != 1
        or len(raw) % DEFAULT_PAGE_SIZE
        or not table_size <= image_size <= vbmeta_offset
        or vbmeta_size < 256
        or vbmeta_offset + vbmeta_size > footer_offset
        or raw[vbmeta_offset : vbmeta_offset + 4] != b"AVB0"
    ):
        raise ValueError("Invalid stock DTBO AVB footer")
    return len(raw)


def default_dtbo_records(
    target: str = "guacamole"
) -> tuple[tuple[int, ...], list[DtboEntryRecord]]:
    specs = [
        spec for spec in STOCK_SM8150_DTBO_ENTRIES
        if TARGET_PROJECTS[target].intersection(spec.dtsi_no)
    ]
    header = (
        DTBO_TABLE_MAGIC,
        0,
        DTBO_HEADER_SIZE,
        DTBO_ENTRY_SIZE,
        len(specs),
        DTBO_HEADER_SIZE,
        DEFAULT_PAGE_SIZE,
        DTBO_HEADER_VERSION,
    )
    records: list[DtboEntryRecord] = []
    for index, spec in enumerate(specs):
        root_props: dict[str, bytes] = {
            "model": spec.model.encode("ascii") + b"\0",
            "compatible": encode_stringlist(spec.compatible),
            "qcom,board-id": encode_u32_cells(spec.board_id),
        }
        if spec.dtsi_no:
            root_props["oplus,dtsi_no"] = encode_u32_cells(spec.dtsi_no)
        if spec.pcb_range:
            root_props["oplus,pcb_range"] = encode_u32_cells(spec.pcb_range)
        records.append(
            DtboEntryRecord(
                index=index,
                entry_meta=spec.entry_meta,
                root_props=root_props,
                payload=b"",
            )
        )
    return header, records


def partial_goods_targets(dtb: bytes) -> dict[str, dict[str, bytes]]:
    nodes = parse_fdt_nodes(dtb)
    symbols = nodes["/__symbols__"]
    parts = {}
    for name, labels in ONEPLUS_PARTIAL_GOODS.items():
        targets = {}
        for label in labels:
            if label not in symbols:
                continue
            path, = decode_stringlist(symbols[label])
            phandle = nodes[path].get("phandle")
            if not phandle or len(phandle) != 4 or phandle in (bytes(4), b"\xff" * 4):
                raise ValueError(f"Invalid phandle for partial goods target {path}")
            targets[label] = phandle
        if targets:
            parts[name] = targets
    return parts


def oxygenos_nfc_overrides(dtb: bytes) -> dict[str, dict[str, bytes]]:
    """Route the stock pn5xx secure element to GPIO49 instead of NQ's GPIO42."""
    nodes = parse_fdt_nodes(dtb)

    def path(label: str) -> str:
        value, = decode_stringlist(nodes["/__symbols__"][label])
        return value

    nfc = path("nfc")
    tlmm = nodes[path("tlmm")]["phandle"]
    gpio = "ese-enable-gpios"
    if nodes[nfc][gpio] != tlmm + encode_u32_cells((42, 0)):
        raise ValueError(f"Unexpected NFC eSE wiring in {nfc}")
    overrides = {nfc: {gpio: tlmm + encode_u32_cells((49, 0))}}
    for label in ("nfc_default_state", "nfc_sleep_state"):
        state = path(label)
        pins = decode_stringlist(nodes[state]["pins"])
        if pins.count("gpio42") != 1 or "gpio49" in pins:
            raise ValueError(f"Unexpected NFC pin group in {state}")
        pins[pins.index("gpio42")] = "gpio49"
        overrides[state] = {"pins": encode_stringlist(pins)}
    return overrides


def oneplus7_haptic_overrides(dtb: bytes) -> dict[str, dict[str, bytes]]:
    """LineageOS and crDroid reuse the first PMIC pulse for effects 1 to 5."""
    nodes = parse_fdt_nodes(dtb)
    root, = decode_stringlist(nodes["/__symbols__"]["pm8150b_haptics"])
    first = nodes[f"{root}/effect@0"]
    overrides = {}
    for index in range(1, 6):
        path = f"{root}/effect@{index}"
        effect = nodes[path]
        if effect["reg"] != encode_u32_cells((index,)):
            raise ValueError(f"Unexpected haptic effect number in {path}")
        props = {key: first[key] for key in ("qcom,waveform", "qcom,lra-period-us")}
        if index != 5:
            props["qcom,brake-pattern"] = first["qcom,brake-pattern"]
        if "qcom,waveform-repeat" in effect:
            props["qcom,waveform-repeat"] = encode_u32_cells((1,))
        overrides[path] = props
    return overrides


def build_identity_overlay(
    entry_root_props: dict[str, bytes],
    native_props: dict[str, bytes],
    partial_goods: dict[str, dict[str, bytes]],
    android_fstab: FdtNode | None,
    overrides: dict[str, dict[str, bytes]],
    target: str = "guacamole",
) -> bytes:
    root_items = tuple(
        (key, entry_root_props[key])
        for key in SELECTOR_PROPS
        if key in entry_root_props
    )
    # Keep the ABL table order and selectors intact. A different board
    # must never receive this target's model, firmware interface or fstab.
    overlay_items: list[tuple[str, bytes]] = []
    fixups = []
    fragments = []
    children = ()
    if is_target_board_entry(entry_root_props, target):
        overlay_items.extend((
            ("model", native_props["model"]),
            ("compatible", native_props["compatible"]),
        ))
        for key in OVERLAY_PASSTHROUGH_PROPS:
            if key in entry_root_props:
                overlay_items.append((key, entry_root_props[key]))
        parts = []
        for name, targets in partial_goods.items():
            props = (("status", b"okay\0"), (PART_TARGETS, b"\xff" * (4 * len(targets))))
            parts.append(FdtNode(name, props))
            for index, label in enumerate(targets):
                ref = f"/fragment@0/__overlay__/soc/{name}:{PART_TARGETS}:{index * 4}"
                fixups.append((label, ref.encode("ascii") + b"\0"))
        children = (FdtNode("soc", (), tuple(parts)),)
        if android_fstab:
            android = FdtNode("android", (), (android_fstab,))
            children += (FdtNode("firmware", (), (android,)),)
        for index, (path, properties) in enumerate(overrides.items(), 1):
            name = f"fragment@{index}"
            key = "ese-enable-gpios"
            if key in properties:
                ref = f"/{name}/__overlay__:{key}:0"
                fixups.append(("tlmm", ref.encode("ascii") + b"\0"))
                properties = properties | {key: b"\xff" * 4 + properties[key][4:]}
            fragments.append(FdtNode(
                name,
                (("target-path", path.encode("ascii") + b"\0"),),
                (FdtNode("__overlay__", tuple(properties.items())),),
            ))

    overlay_tree = FdtNode(
        name="",
        properties=root_items,
        children=(
            FdtNode(name="__fixups__", properties=tuple(fixups)),
            FdtNode(
                name="fragment@0",
                properties=(("target-path", b"/\0"),),
                children=(FdtNode("__overlay__", tuple(overlay_items), children),),
            ),
            *fragments,
        ),
    )
    blob = build_fdt(overlay_tree)
    parsed_props, _ = parse_fdt(blob)
    for key in SELECTOR_PROPS:
        if parsed_props.get(key) != entry_root_props.get(key):
            raise AssertionError(f"Identity overlay altered root selector property {key!r}")
    return blob


def pack_dtbo_table(
    header: tuple[int, ...],
    records: Sequence[DtboEntryRecord],
    overlays: Sequence[bytes],
) -> bytes:
    if len(records) != len(overlays):
        raise ValueError("DTBO metadata and overlay count mismatch")
    page_size = header[6]
    packed = bytearray(header[2] + header[3] * len(overlays))
    for idx, (record, blob) in enumerate(zip(records, overlays)):
        entry_off = header[5] + idx * header[3]
        struct.pack_into(">8I", packed, entry_off, len(blob), len(packed), *record.entry_meta)
        packed.extend(blob)
    total_size = len(packed)
    struct.pack_into(
        ">8I",
        packed,
        0,
        header[0],
        total_size,
        header[2],
        header[3],
        len(overlays),
        header[5],
        page_size,
        header[7],
    )
    packed.extend(bytes((-len(packed)) % page_size))
    return bytes(packed)


def extract_project_ids(root_props: dict[str, bytes]) -> list[int]:
    dtsi_no = decode_u32_cells(root_props.get("oplus,dtsi_no"))
    if dtsi_no:
        return dtsi_no
    return decode_u32_cells(root_props.get("oem,project-id"))


def is_target_board_entry(root_props: dict[str, bytes], target: str = "guacamole") -> bool:
    projects = set(extract_project_ids(root_props))
    return bool(projects & TARGET_PROJECTS[target])


def oos12_get_board_dtb(
    entries_props: Sequence[dict[str, bytes]],
    project: int,
    pcb: int,
    major: int,
    minor: int,
    ddr: int,
) -> tuple[tuple[int, int, int], int] | None:
    """OxygenOS 12 ABL GetBoardDtb board-matching model for SM8150 MTP <8, 0>."""
    best: tuple[tuple[int, int, int], int] | None = None
    for index, props in enumerate(entries_props):
        if decode_u32_cells(props.get("qcom,msm-id")) or decode_u32_cells(props.get("qcom,pmic-id")):
            continue
        board_id = decode_u32_cells(props.get("qcom,board-id"))
        if len(board_id) < 2:
            continue
        variant, subtype = board_id[0], board_id[1]
        subtype = subtype or (variant >> 24)
        if (variant & 0xFF) != 8 or (subtype & 0xFF) != 0:
            continue

        score = (1 << 30) | (1 << 28)
        if (subtype & 0x700) == (ddr << 8):
            score |= 1 << 29
        dt_major = (variant >> 16) & 0xFF
        dt_minor = (variant >> 8) & 0xFF
        if dt_major <= major:
            score |= 1 << (14 if dt_major == major else 13)
        if dt_minor <= minor:
            score |= 1 << (12 if dt_minor == minor else 11)
        if project in extract_project_ids(props):
            score |= 1 << 2
        pcb_range = decode_u32_cells(props.get("oplus,pcb_range"))
        if len(pcb_range) == 2 and pcb_range[0] <= pcb < pcb_range[1]:
            score |= 1 << 1
        elif pcb in decode_u32_cells(props.get("oem,hw-id")):
            score |= 1 << 1

        rank = (score, dt_major, dt_minor)
        if best is None or rank > best[0]:
            best = (rank, index)
    return best


def verify_oneplus_board_selection(
    candidate_records: Sequence[DtboEntryRecord],
    stock_records: Sequence[DtboEntryRecord] | None,
    target: str = "guacamole",
) -> tuple[list[int], int]:
    target_indices = [
        rec.index for rec in candidate_records if is_target_board_entry(rec.root_props, target)
    ]
    projects = TARGET_PROJECTS[target]
    covered = {
        project
        for idx in target_indices
        for project in extract_project_ids(candidate_records[idx].root_props)
    }
    required = projects if stock_records is None else {min(projects)}
    if not required <= covered <= projects:
        raise ValueError(f"Unexpected {target} DTBO projects: {sorted(covered)}")

    cand_props = [rec.root_props for rec in candidate_records]
    stock_props = [rec.root_props for rec in stock_records] if stock_records is not None else None

    checks = 0
    for idx in target_indices:
        props = candidate_records[idx].root_props
        pcb_range = decode_u32_cells(props.get("oplus,pcb_range"))
        if pcb_range != ([12, 55] if target == "guacamoleb" else [0, 55]):
            raise ValueError(f"{target} DTBO entry {idx} has invalid oplus,pcb_range: {pcb_range!r}")
        for project in extract_project_ids(props):
            for pcb in range(pcb_range[0], pcb_range[1]):
                for major in (0, 1, 255):
                    for minor in (0, 1, 255):
                        for ddr in range(8):
                            matched = oos12_get_board_dtb(cand_props, project, pcb, major, minor, ddr)
                            if matched is None or (matched[0][0] & 6) != 6 or matched[1] != idx:
                                raise AssertionError(
                                    f"Board selection failed for project={project} pcb={pcb}: {matched}"
                                )
                            if stock_props is not None:
                                stock_matched = oos12_get_board_dtb(
                                    stock_props, project, pcb, major, minor, ddr
                                )
                                if matched != stock_matched:
                                    raise AssertionError(
                                        f"Board selection drift for project={project} pcb={pcb}: "
                                        f"{matched} != {stock_matched}"
                                    )
                            checks += 1

    if stock_props is not None:
        for rec in candidate_records:
            if rec.index in target_indices:
                continue
            pcb_range = decode_u32_cells(rec.root_props.get("oplus,pcb_range"))
            if len(pcb_range) != 2 or pcb_range[0] >= pcb_range[1]:
                continue
            sample_pcbs = sorted({pcb_range[0], (pcb_range[0] + pcb_range[1]) // 2, pcb_range[1] - 1})
            for project in extract_project_ids(rec.root_props):
                for pcb in sample_pcbs:
                    matched = oos12_get_board_dtb(cand_props, project, pcb, 0, 0, 0)
                    stock_matched = oos12_get_board_dtb(stock_props, project, pcb, 0, 0, 0)
                    if matched != stock_matched:
                        raise AssertionError(
                            f"Non-target board selection drift for project={project} pcb={pcb}: "
                            f"{matched} != {stock_matched}"
                        )
                    checks += 1
    return target_indices, checks


def verify_ufdt_overlays(
    ufdt_apply: Path,
    dtb_path: Path,
    native_props: dict[str, bytes],
    records: Sequence[DtboEntryRecord],
    overlays: Sequence[bytes],
    target_indices: Iterable[int],
    partial_goods: dict[str, dict[str, bytes]],
    android_fstab: FdtNode | None,
    overrides: dict[str, dict[str, bytes]],
) -> tuple[int, int]:
    target_set = set(target_indices)
    target_ok = 0
    total_ok = 0
    orig_nodes = parse_fdt_nodes(dtb_path.read_bytes())
    expected_nodes = orig_nodes.copy()
    for path, properties in overrides.items():
        expected_nodes[path] = orig_nodes[path] | properties
    expected_parts = {
        f"/soc/{name}": {"status": b"okay\0", PART_TARGETS: b"".join(targets.values())}
        for name, targets in partial_goods.items()
    }
    if android_fstab:
        path = "/firmware/android/fstab"
        expected_parts[path] = dict(android_fstab.properties)
        for mount in android_fstab.children:
            expected_parts[f"{path}/{mount.name}"] = dict(mount.properties)
    preserved_paths = [
        path
        for path in orig_nodes
        if any(
            path == prefix or path.startswith(prefix + "/")
            for prefix in PRESERVED_DTB_SUBTREES
        )
    ]

    with tempfile.TemporaryDirectory(prefix="neptune-ufdt-") as tmp:
        tmp_dir = Path(tmp)
        for rec, overlay in zip(records, overlays):
            ov_path = tmp_dir / f"overlay-{rec.index:02d}.dtbo"
            merged_path = tmp_dir / f"merged-{rec.index:02d}.dtb"
            ov_path.write_bytes(overlay)
            proc = subprocess.run(
                [str(ufdt_apply), str(dtb_path), str(ov_path), str(merged_path)],
                capture_output=True,
                text=True,
            )
            if proc.returncode != 0:
                raise RuntimeError(
                    f"clo-ufdt-apply failed on DTBO entry {rec.index}: "
                    f"{proc.stderr.strip() or proc.stdout.strip()}"
                )
            merged_nodes = parse_fdt_nodes(merged_path.read_bytes())
            merged_props = merged_nodes.get("/", {})
            if rec.index not in target_set:
                # CLO UFDT copies the stock selectors from the overlay
                # root even when the fragment itself is empty.
                root = native_props | {
                    key: value for key, value in rec.root_props.items()
                    if not key.startswith("oem,")
                }
                if merged_nodes != orig_nodes | {"/": root}:
                    raise AssertionError(f"Foreign DTBO {rec.index} changed the board")
            else:
                for key in ("compatible", "model"):
                    if merged_props.get(key) != native_props[key]:
                        raise AssertionError(f"Merged DTB {rec.index} corrupted root {key}")
                for key in OVERLAY_PASSTHROUGH_PROPS:
                    if key in rec.root_props and merged_props.get(key) != rec.root_props[key]:
                        raise AssertionError(f"Merged DTB {rec.index} mismatch for {key}")
            for node in REQUIRED_NATIVE_DTB_NODES:
                if node != "/__symbols__" and node not in merged_nodes:
                    raise AssertionError(f"Merged DTB {rec.index} lost node {node}")
            expected = expected_nodes if rec.index in target_set else orig_nodes
            for path in preserved_paths:
                if path not in merged_nodes:
                    raise AssertionError(f"Merged DTB {rec.index} lost preserved node {path}")
                if merged_nodes[path] != expected[path]:
                    raise AssertionError(f"Merged DTB {rec.index} mutated preserved node {path}")
            added = {p: merged_nodes[p] for p in merged_nodes.keys() - orig_nodes.keys()}
            if added != (expected_parts if rec.index in target_set else {}):
                raise AssertionError(f"Unexpected firmware handoff nodes in DTBO {rec.index}")
            total_ok += 1
            if rec.index in target_set:
                target_ok += 1
    return total_ok, target_ok


def add_and_verify_avb_footer(
    avbtool: Path,
    image_path: Path,
    partition_name: str,
    partition_size: int,
) -> str:
    raw_size = image_path.stat().st_size
    if raw_size >= partition_size:
        raise ValueError(
            f"{partition_name} payload ({raw_size} bytes) does not fit "
            f"partition_size ({partition_size} bytes)"
        )

    add_cmd = [
        sys.executable,
        str(avbtool),
        "add_hash_footer",
        "--image",
        str(image_path),
        "--partition_name",
        partition_name,
        "--partition_size",
        str(partition_size),
        "--hash_algorithm",
        "sha256",
    ]
    subprocess.run(add_cmd, check=True)

    final_size = image_path.stat().st_size
    if final_size != partition_size:
        raise AssertionError(
            f"{partition_name} AVB image size {final_size} != expected {partition_size}"
        )

    with image_path.open("rb") as fh:
        fh.seek(-AVB_FOOTER.size, 2)
        footer_magic = fh.read(4)
    if footer_magic != b"AVBf":
        raise AssertionError(f"{partition_name} missing trailing AVBf footer magic: {footer_magic!r}")

    info_proc = subprocess.run(
        [sys.executable, str(avbtool), "info_image", "--image", str(image_path)],
        capture_output=True,
        text=True,
        check=True,
    )
    info = info_proc.stdout
    if f"Partition Name:        {partition_name}" not in info:
        raise AssertionError(f"avbtool info_image missing partition {partition_name} descriptor")
    if "Hash Algorithm:        sha256" not in info:
        raise AssertionError(f"avbtool info_image missing sha256 descriptor for {partition_name}")
    return info


def verify_ramdisk_device(entries: Sequence[CpioEntry], target: str) -> None:
    properties = [
        line for entry in entries if entry.normalized_path == "prop.default"
        for line in entry.data.splitlines()
    ]
    devices = {
        row.split(b"=", 1)[1].decode("ascii")
        for row in properties if row.startswith(b"ro.product.vendor.device=")
    }
    if devices == {"msmnile"}:
        bases = {
            row.split(b"=", 1)[1].split(b".", 1)[0].decode("ascii")
            for row in properties if row.startswith(b"ro.oplus.version.base=")
        }
        if bases != {OOS12_BASE[target]}:
            raise ValueError(f"Unexpected {target} OxygenOS base: {sorted(bases)}")
        return
    if not devices or devices.difference(TARGET_DEVICES[target]):
        raise ValueError(f"Ramdisk devices {sorted(devices)} do not match {target}")


def boot_has_vendor_fstab(dtb: bytes, target: str) -> bool:
    """Match the donor's board in its concatenated Boot Header v2 DTBs."""
    while dtb:
        size = struct.unpack_from(">I", dtb, 4)[0]
        if not 40 <= size <= len(dtb):
            raise ValueError("Invalid boot image DTB size")
        nodes = parse_fdt_nodes(dtb[:size])
        dtb = dtb[size:]
        if is_target_board_entry(nodes["/"], target):
            fstab = "/firmware/android/fstab/"
            return {k for k in nodes if k.startswith(fstab)} == {fstab + "vendor"}
    return False


def select_android_fstab(stock: BootImageV2, target: str) -> FdtNode | None:
    entries, _ = parse_cpio_newc(
        decompress_ramdisk(stock.ramdisk, detect_ramdisk_format(stock.ramdisk))
    )
    verify_ramdisk_device(entries, target)
    fstabs = {
        "first_stage_ramdisk/fstab.qcom",
        "first_stage_ramdisk/system/etc/fstab.qcom",
    }
    mounts = {
        fields[1]
        for e in entries if e.normalized_path in fstabs
        for line in e.data.splitlines()
        if len(fields := line.split(b"#", 1)[0].split()) >= 5
        and b"first_stage_mount" in fields[4].split(b",")
    }
    if stock.recovery_dtbo:
        if mounts or not any(e.normalized_path == "first_stage_ramdisk/fstab.qcom" for e in entries):
            raise ValueError("Expected the OxygenOS recovery ramdisk")
        return OOS12_FSTAB
    if {b"/system", b"/vendor"} <= mounts:
        return None
    # crDroid 11.7 boots system directly and obtains vendor from the DT.
    if not any(e.normalized_path in fstabs for e in entries) and boot_has_vendor_fstab(stock.dtb, target):
        return VENDOR_FSTAB
    raise ValueError("Unknown OOS12 first-stage mount layout")


def stage_installer(
    stage: Path, target: str, records: Sequence[DtboEntryRecord], indices: Sequence[int],
    *, stock_recovery: bool,
) -> None:
    if stage.resolve() == AK3_DIR:
        raise ValueError("Use a private copy of AnyKernel3 for staging")
    projects = sorted({pid for i in indices for pid in extract_project_ids(records[i].root_props)})
    names = TARGET_DEVICES[target]
    if target == "guacamole" and 18831 not in projects:
        names = names[:2]
    if stock_recovery:
        # The installer still checks the hardware project and recovery base.
        names += ("msmnile",)
    properties = "".join(f"device.name{i}={name}\n" for i, name in enumerate(names, 1))
    path = stage / "anykernel.sh"
    script, count = re.subn(r"(?m)(?:^device\.name[0-9]+=.*\n)+", properties, path.read_text())
    if count != 1:
        raise ValueError("Missing or ambiguous AnyKernel3 device properties")
    if target == "guacamoleb":
        script = script.replace("for OnePlus 7 Pro by", "for OnePlus 7 by")
    path.write_text(script)
    (stage / ONEPLUS_PROJECTS.name).write_text("".join(f"{pid}\n" for pid in projects))


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Build verified Boot Header v2 boot.img and OOS12 identity dtbo.img for OnePlus 7 and 7 Pro."
    )
    parser.add_argument("--stock-boot", type=Path, help="Input stock Boot Header v2 boot.img")
    parser.add_argument(
        "--stock-dtbo",
        type=Path,
        help="Optional input stock dtbo.img (uses built-in target selectors if omitted)",
    )
    parser.add_argument("--image", type=Path, help="Uncompressed ARM64 kernel Image")
    parser.add_argument("--image-gz", type=Path, help="Gzip-compressed ARM64 kernel Image.gz")
    parser.add_argument("--target", choices=TARGET_PROJECTS, default="guacamole")
    parser.add_argument("--ak3-dir", type=Path, help="Private AnyKernel3 staging directory")
    parser.add_argument("--dtb", type=Path, required=True, help="Standalone target DTB")
    parser.add_argument("--out-dir", type=Path, required=True, help="Output directory")
    parser.add_argument("--ufdt-apply", type=Path, help="Optional clo-ufdt-apply binary for overlay checks")
    parser.add_argument("--avbtool", type=Path, help="Optional avbtool.py for AVB v2 hash footers")
    parser.add_argument(
        "--plat-sepolicy-cil",
        type=Path,
        help="Optional plat_sepolicy.cil to seed /userdebug_plat_sepolicy.cil on user ramdisks",
    )
    parser.add_argument(
        "--system-image",
        type=Path,
        help="Optional ext4 system.img to extract plat_sepolicy.cil for firmware_load policy",
    )
    parser.add_argument(
        "--boot-partition-size",
        type=int,
        default=DEFAULT_BOOT_PARTITION_SIZE,
        help=f"Boot partition size in bytes (default: {DEFAULT_BOOT_PARTITION_SIZE})",
    )
    parser.add_argument(
        "--dtbo-partition-size",
        type=int,
        help=f"DTBO partition size in bytes (defaults to AVB donor size or {DEFAULT_DTBO_PARTITION_SIZE})",
    )
    parser.add_argument(
        "--gzip-kernel",
        action="store_true",
        help="Pack gzip-compressed Image.gz into boot.img instead of uncompressed Image",
    )
    parser.add_argument(
        "--dtbo-only",
        action="store_true",
        help="Generate and verify only the OOS12 identity dtbo.img",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)

    if not args.dtbo_only:
        missing = [
            flag
            for flag, val in (
                ("--stock-boot", args.stock_boot),
                ("--image", args.image),
                ("--image-gz", args.image_gz),
            )
            if val is None
        ]
        if missing:
            raise SystemExit(f"error: missing required arguments: {', '.join(missing)}")

    args.out_dir.mkdir(parents=True, exist_ok=True)

    dtb_bytes = args.dtb.read_bytes()
    native_props = verify_native_oneplus_dtb(dtb_bytes, args.target)
    print(f"Native DTB verified: {args.dtb} ({len(dtb_bytes)} bytes, /__symbols__ present)")

    stock_boot = None if args.dtbo_only else parse_boot_v2(args.stock_boot.read_bytes())
    dtbo_partition_size = args.dtbo_partition_size
    stock_dtbo_records: list[DtboEntryRecord] | None = None
    if args.stock_dtbo is not None:
        stock_dtbo = args.stock_dtbo.read_bytes()
        dtbo_header, dtbo_records = parse_dtbo_table(stock_dtbo)
        if args.avbtool is not None and dtbo_partition_size is None:
            dtbo_partition_size = stock_dtbo_partition_size(stock_dtbo, dtbo_header[1])
        stock_dtbo_records = dtbo_records
        print(f"Loaded stock DTBO table: {args.stock_dtbo} ({len(dtbo_records)} entries)")
    elif stock_boot and stock_boot.recovery_dtbo:
        dtbo_header, dtbo_records = parse_dtbo_table(stock_boot.recovery_dtbo)
        stock_dtbo_records = dtbo_records
        print(f"Loaded embedded recovery DTBO table ({len(dtbo_records)} entries)")
    else:
        dtbo_header, dtbo_records = default_dtbo_records(args.target)
        print(f"Using built-in SM8150 DTBO selector table ({len(dtbo_records)} entries)")

    if dtbo_partition_size is None:
        dtbo_partition_size = DEFAULT_DTBO_PARTITION_SIZE
    if not 0 < dtbo_partition_size <= MAX_DTBO_PARTITION_SIZE:
        raise ValueError(f"Invalid ABL DTBO partition size: {dtbo_partition_size} bytes")

    if stock_dtbo_records is not None and len(dtbo_records) not in STOCK_DTBO_COUNTS:
        raise ValueError(f"Unexpected OOS12 donor DTBO count: {len(dtbo_records)}")
    if dtbo_header[7] != DTBO_HEADER_VERSION:
        raise ValueError(
            f"Expected DTBO header version {DTBO_HEADER_VERSION}, found {dtbo_header[7]}"
        )
    for rec in dtbo_records:
        if rec.entry_meta != DTBO_ZERO_ENTRY_META:
            raise ValueError(
                f"Expected DTBO entry {rec.index} metadata {DTBO_ZERO_ENTRY_META}, "
                f"found {rec.entry_meta}"
            )

    # H.30 and two-stage ROMs both ship ten-entry tables.
    android_fstab = OOS12_FSTAB if len(dtbo_records) == H41_DTBO_COUNT else None
    if stock_boot:
        version = struct.unpack_from("<I", stock_boot.header, 44)[0] >> 25
        if not 12 <= version <= 17:
            raise ValueError(f"Unexpected OOS12 boot Android version {version}")
        if stock_boot.recovery_dtbo and args.stock_dtbo:
            if stock_boot.recovery_dtbo != stock_dtbo[:dtbo_header[1]]:
                raise ValueError("Recovery DTBO differs from the supplied stock DTBO")
        if not stock_boot.recovery_dtbo and len(dtbo_records) == H41_DTBO_COUNT:
            raise ValueError("Mismatched OxygenOS and two-stage init boot/DTBO images")
        android_fstab = select_android_fstab(stock_boot, args.target)

    partial_goods = partial_goods_targets(dtb_bytes)
    overrides = {}
    if android_fstab is OOS12_FSTAB:
        overrides = oxygenos_nfc_overrides(dtb_bytes)
    elif args.target == "guacamoleb":
        overrides = oneplus7_haptic_overrides(dtb_bytes)
    identity_overlays = [
        build_identity_overlay(
            record.root_props, native_props, partial_goods, android_fstab, overrides, args.target
        )
        for record in dtbo_records
    ]
    dtbo_raw = pack_dtbo_table(dtbo_header, dtbo_records, identity_overlays)

    reparsed_header, reparsed_records = parse_dtbo_table(dtbo_raw)
    if reparsed_header[4] != len(dtbo_records):
        raise AssertionError("Reparsed DTBO table count mismatch")
    if reparsed_header[7] != DTBO_HEADER_VERSION:
        raise AssertionError("Reparsed DTBO table header version mismatch")
    for orig, cand in zip(dtbo_records, reparsed_records):
        if orig.entry_meta != cand.entry_meta:
            raise AssertionError(f"DTBO entry {orig.index} metadata mismatch")
        for key in SELECTOR_PROPS:
            if orig.root_props.get(key) != cand.root_props.get(key):
                raise AssertionError(f"DTBO entry {orig.index} selector {key!r} mismatch")

    target_indices, selection_checks = verify_oneplus_board_selection(
        reparsed_records,
        stock_dtbo_records,
        args.target,
    )
    print(
        f"Identity DTBO verified: {len(reparsed_records)} entries "
        f"({args.target} indices {target_indices}, ver={reparsed_header[7]}), "
        f"{selection_checks} OOS12 GetBoardDtb checks passed, "
        f"payload={len(dtbo_raw)} bytes"
    )

    if args.ufdt_apply is not None:
        total_ok, target_ok = verify_ufdt_overlays(
            args.ufdt_apply,
            args.dtb,
            native_props,
            reparsed_records,
            identity_overlays,
            target_indices,
            partial_goods,
            android_fstab,
            overrides,
        )
        print(
            f"UFDT overlay merge verified via {args.ufdt_apply}: "
            f"{total_ok}/{len(reparsed_records)} total overlays merged "
            f"({target_ok}/{len(target_indices)} {args.target} board/project entries)"
        )

    if args.ak3_dir:
        stage_installer(
            args.ak3_dir, args.target, reparsed_records, target_indices,
            stock_recovery=android_fstab is OOS12_FSTAB,
        )
        if android_fstab is OOS12_FSTAB:
            (args.ak3_dir / "oplus-base").write_text(OOS12_BASE[args.target] + "\n")
            (args.ak3_dir / "recovery_dtbo").write_bytes(dtbo_raw[:reparsed_header[1]])
        elif android_fstab is VENDOR_FSTAB:
            (args.ak3_dir / "vendor-fstab").touch()

    dtbo_out = args.out_dir / "dtbo.img"
    dtbo_out.write_bytes(dtbo_raw)

    boot_out: Path | None = None
    if stock_boot is not None:
        raw_image, image_gz, hdr_image_size = verify_arm64_image_pair(args.image, args.image_gz)
        print(
            f"ARM64 Image guard OK: raw={len(raw_image)} bytes, "
            f"hdr.image_size=0x{hdr_image_size:08x} ({hdr_image_size} bytes) "
            f"< 0x{MAX_ARM64_IMAGE_SIZE:08x} ({MAX_ARM64_IMAGE_SIZE} bytes), "
            f"Image.gz={len(image_gz)} bytes (standalone, no appended DTB)"
        )

        if stock_boot.recovery_dtbo:
            # OxygenOS also loads the board overlay from boot in recovery.
            if not stock_boot.recovery_dtbo.startswith(struct.pack(">I", DTBO_TABLE_MAGIC)):
                raise ValueError("Unexpected recovery DTBO format")
            stock_boot = replace(stock_boot, recovery_dtbo=dtbo_raw[:reparsed_header[1]])
        ramdisk = stock_boot.ramdisk
        seed_plat_cil = extract_plat_sepolicy_cil(args.plat_sepolicy_cil, args.system_image)
        if seed_plat_cil is not None:
            ramdisk_res = patch_ramdisk_sepolicy(ramdisk, seed_plat_cil=seed_plat_cil)
            ramdisk = ramdisk_res.ramdisk
            print(
                f"Ramdisk SELinux check: format={ramdisk_res.ramdisk_format.value}, "
                f"status={ramdisk_res.status.value}, "
                f"patched_paths={list(ramdisk_res.patched_paths)}, "
                f"force_debuggable={ramdisk_res.has_force_debuggable}, "
                f"adb_debug_prop={ramdisk_res.has_adb_debug_prop}, "
                f"ramdisk={len(ramdisk)} bytes"
            )
        else:
            print(f"Original ramdisk preserved: {len(ramdisk)} bytes")

        ramdisk_padded = align_up(len(ramdisk), stock_boot.page_size)
        efi_required = (
            ABL_KERNEL_LOAD_OFFSET
            + max(len(raw_image), hdr_image_size)
            + ramdisk_padded
            + 2 * stock_boot.page_size
            + ABL_DTB_MARGIN
        )
        if efi_required > ABL_EFI_RESERVATION_LIMIT:
            raise ValueError(
                f"EFI fallback memory reservation 0x{efi_required:08x} exceeds "
                f"ABL limit 0x{ABL_EFI_RESERVATION_LIMIT:08x}"
            )
        print(
            f"ABL EFI memory budget OK: required=0x{efi_required:08x} "
            f"({efi_required} bytes) <= 0x{ABL_EFI_RESERVATION_LIMIT:08x}"
        )

        kernel_payload = image_gz if args.gzip_kernel else raw_image
        kernel_kind = "Image.gz" if args.gzip_kernel else "Image"
        boot_raw = repack_boot_v2(stock_boot, kernel_payload, ramdisk, dtb_bytes)
        boot_out = args.out_dir / "boot.img"
        boot_out.write_bytes(boot_raw)
        print(
            f"Boot Header v2 repacked: {boot_out} ({len(boot_raw)} bytes unsigned, "
            f"kernel={kernel_kind} ({len(kernel_payload)} bytes), "
            f"dtb_addr=0x{stock_boot.dtb_addr:08x}, page_size={stock_boot.page_size})"
        )

    if args.avbtool is not None:
        if boot_out is not None:
            boot_info = add_and_verify_avb_footer(
                args.avbtool,
                boot_out,
                "boot",
                args.boot_partition_size,
            )
            print(
                f"AVB boot.img verified: size={boot_out.stat().st_size} bytes, "
                f"SHA256={hashlib.sha256(boot_out.read_bytes()).hexdigest()}"
            )
            for line in boot_info.splitlines():
                if any(k in line for k in ("Image size:", "Original image size:", "Partition Name:", "Hash Algorithm:", "Digest:")):
                    print(f"  {line.strip()}")

        dtbo_info = add_and_verify_avb_footer(
            args.avbtool,
            dtbo_out,
            "dtbo",
            dtbo_partition_size,
        )
        print(
            f"AVB dtbo.img verified: size={dtbo_out.stat().st_size} bytes, "
            f"SHA256={hashlib.sha256(dtbo_out.read_bytes()).hexdigest()}"
        )
        for line in dtbo_info.splitlines():
            if any(k in line for k in ("Image size:", "Original image size:", "Partition Name:", "Hash Algorithm:", "Digest:")):
                print(f"  {line.strip()}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
