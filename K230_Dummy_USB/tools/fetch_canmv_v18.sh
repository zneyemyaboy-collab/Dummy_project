#!/usr/bin/env bash
set -euo pipefail

readonly BUILD_ROOT="/opt/k230build"
readonly SOURCE_ROOT="${BUILD_ROOT}/canmv-v1.8"
readonly VENV_ROOT="${BUILD_ROOT}/venv"
readonly BIN_ROOT="${BUILD_ROOT}/bin"
readonly CACHE_ROOT="${BUILD_ROOT}/cache"
readonly LOG_ROOT="${BUILD_ROOT}/logs"
readonly REPO_TOOL="${BIN_ROOT}/repo"

if [[ "${EUID}" -eq 0 ]]; then
    echo "ERROR: run this script as the normal build user" >&2
    exit 1
fi
if [[ ! -f "${BUILD_ROOT}/.root_setup_complete" ]]; then
    echo "ERROR: root setup has not completed" >&2
    exit 1
fi
if [[ "$(findmnt -nro SOURCE "${BUILD_ROOT}")" != "/dev/sdb1" ]]; then
    echo "ERROR: build root is not mounted from /dev/sdb1" >&2
    exit 1
fi

mkdir -p "${SOURCE_ROOT}" "${BIN_ROOT}" "${CACHE_ROOT}/pip" "${LOG_ROOT}"
export PIP_CACHE_DIR="${CACHE_ROOT}/pip"

if [[ ! -x "${VENV_ROOT}/bin/python3" ]]; then
    python3 -m venv "${VENV_ROOT}"
fi
"${VENV_ROOT}/bin/python3" -m pip install --upgrade pip
"${VENV_ROOT}/bin/python3" -m pip install \
    pyyaml pycryptodome gmssl jsonschema jinja2 'scons==3.1.2'

if [[ ! -x "${REPO_TOOL}" ]]; then
    curl --fail --location \
        https://storage.googleapis.com/git-repo-downloads/repo \
        --output "${REPO_TOOL}"
    chmod 755 "${REPO_TOOL}"
fi

cd "${SOURCE_ROOT}"
if [[ ! -d .repo ]]; then
    "${REPO_TOOL}" init \
        -u https://github.com/canmv-k230/manifest \
        -b master \
        -m canmv_v1.8.xml \
        --repo-url=https://github.com/canmv-k230/git-repo.git \
        --repo-branch=stable
fi

"${REPO_TOOL}" sync -j4
"${REPO_TOOL}" manifest -r -o "${LOG_ROOT}/canmv_v1.8_pinned.xml"

echo "===== SOURCE VERSIONS ====="
git -C "${SOURCE_ROOT}" rev-parse HEAD
git -C "${SOURCE_ROOT}/src/rtsmart/rtsmart" describe --always --dirty
git -C "${SOURCE_ROOT}/src/canmv" describe --always --dirty
df -h "${BUILD_ROOT}" /
echo "SOURCE_SYNC_COMPLETE"
