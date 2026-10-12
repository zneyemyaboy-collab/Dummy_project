#!/usr/bin/env bash
set -euo pipefail

readonly TARGET_DISK="/dev/sdb"
readonly TARGET_PARTITION="/dev/sdb1"
readonly TARGET_BYTES="85899345920"
readonly TARGET_LABEL="k230build"
readonly MOUNT_POINT="/opt/k230build"
readonly BUILD_USER="liyq"

if [[ "${EUID}" -ne 0 ]]; then
    echo "ERROR: run this script with sudo" >&2
    exit 1
fi

if [[ ! -b "${TARGET_DISK}" ]]; then
    echo "ERROR: ${TARGET_DISK} is not present" >&2
    exit 1
fi

actual_bytes="$(lsblk -bdnro SIZE "${TARGET_DISK}")"
if [[ "${actual_bytes}" != "${TARGET_BYTES}" ]]; then
    echo "ERROR: refusing unexpected disk size ${actual_bytes}" >&2
    exit 1
fi

root_source="$(findmnt -nro SOURCE /)"
if [[ "${root_source}" == "${TARGET_DISK}"* ]]; then
    echo "ERROR: refusing to modify the root filesystem disk" >&2
    exit 1
fi

if [[ -b "${TARGET_PARTITION}" ]]; then
    existing_label="$(blkid -s LABEL -o value "${TARGET_PARTITION}" || true)"
    existing_type="$(blkid -s TYPE -o value "${TARGET_PARTITION}" || true)"
    if [[ "${existing_label}" != "${TARGET_LABEL}" ||
          "${existing_type}" != "ext4" ]]; then
        echo "ERROR: ${TARGET_PARTITION} exists with unexpected contents" >&2
        exit 1
    fi
    echo "Existing ${TARGET_LABEL} filesystem verified"
else
    child_count="$(lsblk -nrpo NAME "${TARGET_DISK}" | tail -n +2 | wc -l)"
    disk_type="$(blkid -s TYPE -o value "${TARGET_DISK}" || true)"
    if [[ "${child_count}" -ne 0 || -n "${disk_type}" ]]; then
        echo "ERROR: refusing a non-empty target disk" >&2
        exit 1
    fi

    echo "Creating GPT and ext4 filesystem on verified empty ${TARGET_DISK}"
    parted --script "${TARGET_DISK}" \
        mklabel gpt \
        mkpart primary ext4 1MiB 100%
    udevadm settle
    if [[ ! -b "${TARGET_PARTITION}" ]]; then
        partprobe "${TARGET_DISK}"
        udevadm settle
    fi
    mkfs.ext4 -F -L "${TARGET_LABEL}" "${TARGET_PARTITION}"
fi

mkdir -p "${MOUNT_POINT}"
filesystem_uuid="$(blkid -s UUID -o value "${TARGET_PARTITION}")"
if ! grep -qE "^[^#]+[[:space:]]+${MOUNT_POINT//\//\\/}[[:space:]]" /etc/fstab; then
    printf 'UUID=%s %s ext4 defaults,nofail 0 2\n' \
        "${filesystem_uuid}" "${MOUNT_POINT}" >> /etc/fstab
fi
mountpoint -q "${MOUNT_POINT}" || mount "${MOUNT_POINT}"
chown "${BUILD_USER}:${BUILD_USER}" "${MOUNT_POINT}"

export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends \
    make autoconf automake bison flex gcc g++ gawk \
    libncurses5-dev pkg-config libconfuse-dev libssl-dev \
    python3 python3-pip python-is-python3 python3-venv \
    cmake libyaml-dev scons mtools bzip2 curl git git-lfs \
    openssh-client rsync dosfstools ca-certificates file bc cpio \
    unzip fakeroot pigz
apt-get clean
git lfs install --system

install -d -o "${BUILD_USER}" -g "${BUILD_USER}" \
    "${MOUNT_POINT}/canmv-v1.8" \
    "${MOUNT_POINT}/venv"
touch "${MOUNT_POINT}/.root_setup_complete"
chown "${BUILD_USER}:${BUILD_USER}" "${MOUNT_POINT}/.root_setup_complete"

echo "K230_BUILD_ROOT=${MOUNT_POINT}"
df -h "${MOUNT_POINT}" /
echo "ROOT_SETUP_COMPLETE"
