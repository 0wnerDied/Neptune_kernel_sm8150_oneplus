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
if [[ "${TARGET}" == guacamoleb ]]; then
    DIST_DIR="${DIST_DIR:-dist/${TARGET}}"
    KNAME="${KNAME:-NeptuneKernel-${TARGET}}"
fi
RAW_DIST_DIR="${DIST_DIR:-dist}"

if [[ "${RAW_OUT_DIR}" == /* ]]; then
    OUT_DIR="${RAW_OUT_DIR}"
else
    OUT_DIR="${ROOT_DIR}/${RAW_OUT_DIR}"
fi

if [[ "${RAW_DIST_DIR}" == /* ]]; then
    DIST_DIR="${RAW_DIST_DIR}"
else
    DIST_DIR="${ROOT_DIR}/${RAW_DIST_DIR}"
fi

SKIP_BUILD=0
for arg in "$@"; do
    case "${arg}" in
        skip|--skip-build)
            SKIP_BUILD=1
            ;;
        -h|--help)
            echo "Usage: TARGET=guacamole|guacamoleb $0 [skip|--skip-build]"
            exit 0
            ;;
        *)
            echo "error: unknown argument '${arg}'" >&2
            exit 1
            ;;
    esac
done

START_TS="$(date +%s)"

if [[ "${SKIP_BUILD}" -eq 0 ]]; then
    TARGET="${TARGET}" OUT_DIR="${OUT_DIR}" "${ROOT_DIR}/build.sh"
fi

IMAGE_PATH="${OUT_DIR}/arch/arm64/boot/Image"
IMAGE_GZ_PATH="${OUT_DIR}/arch/arm64/boot/Image.gz"
DTB_PATH="${OUT_DIR}/arch/arm64/boot/dts/${DTB_TARGET}"
AK3_SRC="${ROOT_DIR}/scripts/AnyKernel3"
PAIR_SCRIPT="${ROOT_DIR}/scripts/make_guacamole_boot_pair.py"

for req in "${IMAGE_PATH}" "${IMAGE_GZ_PATH}" "${DTB_PATH}" "${AK3_SRC}/anykernel.sh" "${PAIR_SCRIPT}"; do
    if [[ ! -f "${req}" ]]; then
        echo "error: missing required input ${req}" >&2
        exit 1
    fi
done

source "${AK3_SRC}/guacamole-abl-layout"
python3 - "${IMAGE_PATH}" "${IMAGE_GZ_PATH}" "${MAX_ARM64_IMAGE_SIZE}" <<'PY'
import gzip
import struct
import sys
from pathlib import Path

max_size = int(sys.argv[3], 16)
raw = Path(sys.argv[1]).read_bytes()
gz_raw = gzip.decompress(Path(sys.argv[2]).read_bytes())

if raw != gz_raw:
    sys.exit("error: Image.gz payload does not match uncompressed Image")
if len(raw) < 64 or raw[56:60] != b"ARMd":
    sys.exit("error: invalid ARM64 Image header")

(hdr_image_size,) = struct.unpack_from("<Q", raw, 16)
if hdr_image_size == 0 or hdr_image_size >= max_size:
    sys.exit(
        f"error: ABL hdr.image_size guard tripped: "
        f"0x{hdr_image_size:08x} >= 0x{max_size:08x}"
    )

print(
    f"Verified Image.gz matches Image: "
    f"hdr.image_size=0x{hdr_image_size:08x} < 0x{max_size:08x}"
)
PY

VERSION_STR="$(tr -d '[:space:]' < "${ROOT_DIR}/version")"
SHORT_SHA="$(git -C "${ROOT_DIR}" rev-parse --short=8 HEAD)"
KNAME="${KNAME:-NeptuneKernel}"
ZIPNAME="${KNAME}-${VERSION_STR}-${SHORT_SHA}.zip"
ZIP_OUT="${ZIP_OUT:-${DIST_DIR}/${ZIPNAME}}"
DIST_ARTIFACTS=(Image Image.gz "${DTB_TARGET##*/}" dtbo.img save-pstore.sh)

mkdir -p "${OUT_DIR}" "${DIST_DIR}"

if [[ -z "${AVBTOOL:-}" && -f "/tmp/neptune-ice-oos11-pair/avbtool.py" ]]; then
    AVBTOOL="/tmp/neptune-ice-oos11-pair/avbtool.py"
fi
if [[ -z "${UFDT_APPLY:-}" && -x "/tmp/neptune-umaru-boot-audit/clo-ufdt-apply" ]]; then
    UFDT_APPLY="/tmp/neptune-umaru-boot-audit/clo-ufdt-apply"
fi

cp -f "${IMAGE_PATH}" "${DIST_DIR}/Image"
cp -f "${IMAGE_GZ_PATH}" "${DIST_DIR}/Image.gz"
cp -f "${DTB_PATH}" "${DIST_DIR}/${DTB_TARGET##*/}"
cp -f "${ROOT_DIR}/scripts/save-pstore.sh" "${DIST_DIR}/"

STAGE_DIR="$(mktemp -d "${OUT_DIR}/.ak3-stage.XXXXXX")"
TMP_ZIP="${STAGE_DIR}.zip"
cleanup() {
    rm -rf -- "${STAGE_DIR}" "${TMP_ZIP}"
}
trap cleanup EXIT

cp -a "${AK3_SRC}/." "${STAGE_DIR}/"

if [[ -n "${STOCK_BOOT:-}" ]]; then
    PAIR_CMD=(
        python3 "${PAIR_SCRIPT}"
        --target "${TARGET}" --ak3-dir "${STAGE_DIR}"
        --stock-boot "${STOCK_BOOT}"
        --image "${IMAGE_PATH}"
        --image-gz "${IMAGE_GZ_PATH}"
        --gzip-kernel
        --dtb "${DTB_PATH}"
        --out-dir "${DIST_DIR}"
    )
    if [[ -n "${STOCK_DTBO:-}" ]]; then
        PAIR_CMD+=(--stock-dtbo "${STOCK_DTBO}")
    fi
    if [[ -n "${SYSTEM_IMAGE:-}" ]]; then
        PAIR_CMD+=(--system-image "${SYSTEM_IMAGE}")
    fi
    if [[ -n "${PLAT_SEPOLICY_CIL:-}" ]]; then
        PAIR_CMD+=(--plat-sepolicy-cil "${PLAT_SEPOLICY_CIL}")
    fi
    if [[ -n "${UFDT_APPLY:-}" ]]; then
        PAIR_CMD+=(--ufdt-apply "${UFDT_APPLY}")
    fi
    if [[ -n "${AVBTOOL:-}" ]]; then
        PAIR_CMD+=(--avbtool "${AVBTOOL}")
    fi
    "${PAIR_CMD[@]}"
    DIST_ARTIFACTS+=(boot.img)
else
    DIST_DTBO_CMD=(
        python3 "${PAIR_SCRIPT}"
        --target "${TARGET}" --ak3-dir "${STAGE_DIR}"
        --dtbo-only
        --dtb "${DTB_PATH}"
        --out-dir "${DIST_DIR}"
    )
    if [[ -n "${STOCK_DTBO:-}" ]]; then
        DIST_DTBO_CMD+=(--stock-dtbo "${STOCK_DTBO}")
    fi
    if [[ -n "${UFDT_APPLY:-}" ]]; then
        DIST_DTBO_CMD+=(--ufdt-apply "${UFDT_APPLY}")
    fi
    if [[ -n "${AVBTOOL:-}" ]]; then
        DIST_DTBO_CMD+=(--avbtool "${AVBTOOL}")
    fi
    "${DIST_DTBO_CMD[@]}"
fi

cp -f "${IMAGE_PATH}" "${STAGE_DIR}/Image"
cp -f "${DTB_PATH}" "${STAGE_DIR}/dtb"
cp -f "${DIST_DIR}/dtbo.img" "${STAGE_DIR}/dtbo.img"
cp -f "${ROOT_DIR}/version" "${STAGE_DIR}/version"

mkdir -p "$(dirname "${ZIP_OUT}")"
rm -f -- "${TMP_ZIP}" "${ZIP_OUT}"

(
    cd "${STAGE_DIR}"
    if command -v zip >/dev/null 2>&1; then
        zip -r9q "${TMP_ZIP}" .
    elif command -v 7z >/dev/null 2>&1; then
        7z a -tzip -mx=9 "${TMP_ZIP}" . >/dev/null
    else
        echo "error: neither zip nor 7z is installed" >&2
        exit 1
    fi
)

if command -v zipalign >/dev/null 2>&1; then
    zipalign -f 4 "${TMP_ZIP}" "${ZIP_OUT}"
    rm -f -- "${TMP_ZIP}"
else
    mv -f "${TMP_ZIP}" "${ZIP_OUT}"
fi

DIST_ARTIFACTS+=("$(realpath --relative-to="${DIST_DIR}" "${ZIP_OUT}")")

END_TS="$(date +%s)"
ELAPSED="$((END_TS - START_TS))"

(
    cd "${DIST_DIR}"
    sha256sum -- "${DIST_ARTIFACTS[@]}" > SHA256SUMS
    echo "Release artifacts assembled in ${ELAPSED}s under ${DIST_DIR}:"
    ls -lh -- "${DIST_ARTIFACTS[@]}" SHA256SUMS
)
