#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="${TARGET:-guacamole}"
case "${TARGET}" in
    guacamole|guacamoleb) ;;
    *) echo "error: unsupported target ${TARGET}" >&2; exit 1 ;;
esac
DTB_TARGET="qcom/sm8150-oneplus-${TARGET}.dtb"
RAW_OUT_DIR="${OUT_DIR:-out}"

if [[ "${RAW_OUT_DIR}" == /* ]]; then
    OUT_DIR="${RAW_OUT_DIR}"
else
    OUT_DIR="${ROOT_DIR}/${RAW_OUT_DIR}"
fi

if [[ -f /root/tools/neptune-ack-7.3/env.sh ]]; then
    # shellcheck disable=SC1091
    source /root/tools/neptune-ack-7.3/env.sh
fi

export ARCH=arm64
export LLVM="${LLVM:-1}"
export KBUILD_BUILD_USER="${KBUILD_BUILD_USER:-0wnerDied}"
export KBUILD_BUILD_HOST="${KBUILD_BUILD_HOST:-Neptune}"

JOBS="${JOBS:-$(nproc --all)}"
source "${ROOT_DIR}/scripts/AnyKernel3/oneplus-sm8150-abl-layout"

MAKE_ARGS=(
    -C "${ROOT_DIR}"
    "ARCH=${ARCH}"
    "LLVM=${LLVM}"
    "O=${OUT_DIR}"
)

verify_inline_config() {
    local cfg="${OUT_DIR}/.config"
    local mod_lines

    if [[ ! -f "${cfg}" ]]; then
        echo "error: missing generated config ${cfg}" >&2
        exit 1
    fi

    if ! grep -qx '# CONFIG_MODULES is not set' "${cfg}"; then
        echo "error: inline build requires '# CONFIG_MODULES is not set' in ${cfg}" >&2
        exit 1
    fi

    mod_lines="$(grep '=m$' "${cfg}" || true)"
    if [[ -n "${mod_lines}" ]]; then
        echo "error: found loadable module entries (=m) in ${cfg}:" >&2
        printf '%s\n' "${mod_lines}" >&2
        exit 1
    fi
}

verify_arm64_image_size() {
    local image_path="$1"

    python3 - "${image_path}" "${MAX_ARM64_IMAGE_SIZE}" <<'PY'
import struct
import sys
from pathlib import Path

image_path = Path(sys.argv[1])
max_size = int(sys.argv[2], 16)

if not image_path.is_file():
    sys.exit(f"error: missing uncompressed kernel image {image_path}")

data = image_path.read_bytes()
if len(data) < 64:
    sys.exit(f"error: truncated ARM64 Image ({len(data)} bytes)")

magic = data[56:60]
if magic != b"ARMd":
    sys.exit(f"error: invalid ARM64 Image magic {magic!r} in {image_path}")

(hdr_image_size,) = struct.unpack_from("<Q", data, 16)
if hdr_image_size == 0 or hdr_image_size >= max_size:
    sys.exit(
        f"error: ABL hdr.image_size guard tripped: "
        f"hdr.image_size=0x{hdr_image_size:08x} ({hdr_image_size} bytes) "
        f">= limit 0x{max_size:08x} ({max_size} bytes)"
    )

if len(data) >= max_size:
    sys.exit(
        f"error: raw Image file size 0x{len(data):08x} ({len(data)} bytes) "
        f">= limit 0x{max_size:08x} ({max_size} bytes)"
    )

print(
    f"ARM64 Image guard OK: raw={len(data)} bytes, "
    f"hdr.image_size=0x{hdr_image_size:08x} ({hdr_image_size} bytes) "
    f"< 0x{max_size:08x} ({max_size} bytes)"
)
PY
}

mkdir -p "${OUT_DIR}"

echo "Configuring neptune_defconfig in ${OUT_DIR} (LLVM=${LLVM})"
make "${MAKE_ARGS[@]}" neptune_defconfig
verify_inline_config

echo "Building inline Image and Image.gz (-j${JOBS})"
make "${MAKE_ARGS[@]}" -j"${JOBS}" Image Image.gz

echo "Building ${DTB_TARGET} with W=1"
make "${MAKE_ARGS[@]}" -j"${JOBS}" W=1 "${DTB_TARGET}"

verify_inline_config

IMAGE_PATH="${OUT_DIR}/arch/arm64/boot/Image"
IMAGE_GZ_PATH="${OUT_DIR}/arch/arm64/boot/Image.gz"
DTB_PATH="${OUT_DIR}/arch/arm64/boot/dts/${DTB_TARGET}"

for artifact in "${IMAGE_PATH}" "${IMAGE_GZ_PATH}" "${DTB_PATH}"; do
    if [[ ! -f "${artifact}" ]]; then
        echo "error: expected build artifact missing: ${artifact}" >&2
        exit 1
    fi
done

verify_arm64_image_size "${IMAGE_PATH}"

echo "Build complete:"
echo "  Image:    ${IMAGE_PATH} ($(wc -c < "${IMAGE_PATH}") bytes)"
echo "  Image.gz: ${IMAGE_GZ_PATH} ($(wc -c < "${IMAGE_GZ_PATH}") bytes)"
echo "  DTB:      ${DTB_PATH} ($(wc -c < "${DTB_PATH}") bytes)"
