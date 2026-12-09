#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RAW_OUT_DIR="${OUT_DIR:-out}"
RAW_DIST_DIR="${DIST_DIR:-dist}"
CLEAN_DIST=0

for arg in "$@"; do
    case "${arg}" in
        --dist|--all)
            CLEAN_DIST=1
            ;;
        -h|--help)
            echo "Usage: $0 [--dist|--all]"
            exit 0
            ;;
        *)
            echo "error: unknown argument '${arg}'" >&2
            exit 1
            ;;
    esac
done

resolve_dir() {
    local raw="$1"
    if [[ "${raw}" == /* ]]; then
        printf '%s\n' "${raw}"
    else
        printf '%s\n' "${ROOT_DIR}/${raw}"
    fi
}

CANON_ROOT="$(realpath -m "${ROOT_DIR}")"
CANON_HOME="$(realpath -m "${HOME:-/nonexistent}")"

clean_dir() {
    local label="$1"
    local target="$2"
    local canon

    canon="$(realpath -m "${target}")"
    if [[ -z "${canon}" || "${canon}" == "/" || "${canon}" == "${CANON_ROOT}" || "${canon}" == "${CANON_HOME}" ]]; then
        echo "error: refusing to clean unsafe ${label} '${target}'" >&2
        exit 1
    fi

    if [[ -e "${canon}" ]]; then
        echo "Cleaning ${label}: ${canon}"
        rm -rf -- "${canon}"
    else
        echo "${label} already clean: ${canon}"
    fi
}

clean_dir "build output directory" "$(resolve_dir "${RAW_OUT_DIR}")"

if [[ -d "${CANON_ROOT}/kernelzip" ]]; then
    echo "Cleaning staging directory: ${CANON_ROOT}/kernelzip"
    rm -rf -- "${CANON_ROOT}/kernelzip"
fi

if [[ "${CLEAN_DIST}" -eq 1 ]]; then
    clean_dir "distribution directory" "$(resolve_dir "${RAW_DIST_DIR}")"
fi
