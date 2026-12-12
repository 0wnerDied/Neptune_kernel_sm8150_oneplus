#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Build in a VM-only output directory. Never change the phone's defconfig.
set -euo pipefail

src=$(realpath "${1:?kernel source}")
out=$(realpath -m "${2:?VM build directory}")
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$out"
cd "$src"
if [[ -r /root/tools/neptune-ack-7.3/env.sh ]]; then
	source /root/tools/neptune-ack-7.3/env.sh
fi
export KCFLAGS=-Werror WERROR=1
args=(ARCH=arm64 "LLVM=${LLVM:-1}" "O=$out")
if [[ -e "$out/.config" ]] && ! grep -qx 'CONFIG_LOCALVERSION="-qemu-ufs"' "$out/.config"; then
	echo "Choose a separate output directory for the VM build" >&2
	exit 1
fi
make "${args[@]}" neptune_defconfig
scripts/config --file "$out/.config" -e PCI -e PCI_HOST_GENERIC \
	-e SCSI_UFSHCD_PCI --set-str LOCALVERSION "-qemu-ufs"
make "${args[@]}" olddefconfig
for key in PCI PCI_HOST_GENERIC SCSI_UFSHCD_PCI; do
	grep -qx "CONFIG_$key=y" "$out/.config"
done

# OnePlus init.target.rc waits for this platform path before mounting metadata.
python3 - "$out" <<'PY'
import json
import sys
from pathlib import Path

out = Path(sys.argv[1])
source = Path("drivers/of/platform.c").resolve()
marker = "static const struct oneplus_sm8150_legacy_device oneplus_sm8150_legacy_devices[] __initconst = {\n"
entry = '''	{
		.path = "/soc/pcie@10000000",
		.match = OF_DEV_AUXDATA("pci-host-ecam-generic", 0x4010000000ULL,
					"1d84000.ufshc", NULL),
	},
'''
text = source.read_text()
if text.count(marker) != 1:
    raise ValueError("OnePlus platform naming table missing")
vm_source = out / "qemu-of.c"
vm_source.write_text(text.replace(marker, marker + entry))
mapping = {"type": "file", "name": str(source), "external-contents": str(vm_source)}
(out / "qemu-vfs.json").write_text(json.dumps({"version": 0, "roots": [mapping]}))
PY
make "${args[@]}" "CFLAGS_platform.o=-ivfsoverlay $out/qemu-vfs.json" \
	-j"${JOBS:-24}" Image
cat > "$out/trace.list" <<EOF
dir /dev 0755 0 0
dir /bin 0755 0 0
dir /proc 0755 0 0
dir /sys 0755 0 0
dir /trace 0755 0 0
nod /dev/console 0600 0 0 c 5 1
file /bin/busybox $src/scripts/AnyKernel3/tools/busybox 0755 0 0
file /init $here/trace-init 0755 0 0
EOF
"$out/usr/gen_init_cpio" "$out/trace.list" >"$out/trace.cpio"
cat "$out/include/config/kernel.release"
