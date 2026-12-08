#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Extract native OnePlus 7 Pro sensor firmware from Ice Umaru modules."""

import argparse
import hashlib
import struct
from pathlib import Path

# First entry is initialization, second is the driver default mode.
TABLES = {
    "imx586": (
        (0xd30f8, 1710), (0xb8938, 100), (0xbd568, 98), (0xbfa70, 99),
        (0xc1fd8, 99), (0xc4540, 99), (0xc6b28, 221), (0xcbe58, 94),
        (0xce220, 94), (0xd05e8, 100),
    ),
    "imx481": ((0x266b8, 205), (0x1f198, 147), (0x22940, 147)),
    "imx471": ((0x18ad0, 153), (0x15e08, 57), (0x14860, 57), (0x173b0, 57)),
    "s5k3m5": ((0x4c8b0, 919),),
}

# IHDR entry and exit followed by the iZoom crop entry and exit.
IMX586_SEAMLESS = ((0xfb258, 387), (0x104378, 41), (0x1052f8, 47), (0x106498, 47))

# Module name, table offset relative to the first variant, and exact source hash.
MODULES = {
    "imx586": (
        ("semco", 0, "dbf55717bc1a2fd86488a5da82bcf8ea736f6cf6db05b45601515db61868fda5"),
        ("semco_2nd_lens", 0, "90749afd8559f139a021a42f66de6018bddba7118bf48b7d186a5c3d3cc93c8b"),
        ("ofilm", 0xe0, "2973e4bc8f4cde86e7cc32e8a5efba39aa5f94777724aa7be658768b4aeb77f0"),
    ),
    "imx481": (
        ("semco", 0, "11c55f19bfc79ccacce367386c1b60823f7bee0b8d5009c08d506d031f7c63c7"),
        ("ofilm", 8, "d5271c842c96f8a095927152a9b9bd9f0650b0aee468a83f354d6d9253adde0d"),
    ),
    "imx471": (
        ("sunny", 0, "deff3c56c5310746f4790e8dbbfab4fa3ca960c92041f73855dfee874251c90e"),
    ),
    "s5k3m5": (
        ("semco", 0, "f9aea688d80ac2996325a4cd4ebe21cf5538cd5de7e57522d2740cf07a577234"),
        ("ofilm", 0xe0, "195c477c927d3bc6a6da548ad2035c89b1698f70940ce01b67350a97a80b8101"),
    ),
}

FIRMWARE = {
    "imx586": "sony/imx586-guacamole",
    "imx481": "sony/imx481-guacamole",
    "imx471": "sony/imx471-guacamole-sunny",
    "s5k3m5": "samsung/s5k3m5-guacamole-v103",
}


def pack_table(raw, offset, count, byte_values):
    data = offset + 80 * count - 16
    first_index, = struct.unpack_from("<Q", raw, offset + 16)
    packed = bytearray()
    for i in range(count):
        addr, size, index, addr_width, width, op, delays, delay_index = (
            struct.unpack_from("<8Q", raw, offset + 80 * i)
        )
        value, delay = struct.unpack_from("<2Q", raw, data + 16 * i)
        if (size, index, addr_width, op, delays, delay_index) != (
            1, first_index + 3 * i, 2, 0, 1, index + 1,
        ) or not (width in (1, 2) and value < 1 << (8 * width)
                  and addr <= 0xffff and delay <= 0xffff):
            raise ValueError(f"invalid register entry {i} at {offset:#x}")
        if byte_values:
            if width != 1 or delay:
                raise ValueError(f"expected a byte write at {offset:#x}, entry {i}")
            packed += struct.pack(">HB", addr, value)
        else:
            packed += struct.pack(">HHHB", addr, value, delay, width)

    return bytes(packed)


def extract_tables(module_dir, sensor, tables):
    variants = []
    for variant, delta, expected_hash in MODULES[sensor]:
        path = module_dir / f"com.qti.sensormodule.{variant}_{sensor}.bin"
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != expected_hash:
            raise ValueError(f"unexpected SHA-256 for {path}")
        variants.append([
            pack_table(raw, offset + delta, count, sensor != "s5k3m5")
            for offset, count in tables
        ])

    if any(tables != variants[0] for tables in variants[1:]):
        raise ValueError(f"{sensor} module variants disagree on their register tables")
    return variants[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("module_dir", type=Path)
    parser.add_argument("firmware_dir", type=Path, help="output firmware root")
    args = parser.parse_args()
    for sensor, name in FIRMWARE.items():
        sizes = TABLES[sensor]
        tables = extract_tables(
            args.module_dir, sensor, sizes + IMX586_SEAMLESS if sensor == "imx586" else sizes,
        )
        path = args.firmware_dir / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.with_suffix(".bin").write_bytes(b"".join(tables[:2]))
        if len(sizes) > 2:
            path.with_name(path.name + "-modes.bin").write_bytes(b"".join(tables[2:len(sizes)]))
        if sensor == "imx586":
            path.with_name(path.name + "-seamless.bin").write_bytes(b"".join(tables[len(sizes):]))


if __name__ == "__main__":
    main()
