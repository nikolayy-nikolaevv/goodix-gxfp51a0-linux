#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DKMS_NAME="gxfp51a0"
DKMS_VER="1.0.0"
DKMS_SRC="/usr/src/${DKMS_NAME}-${DKMS_VER}"
TOD_DIR="/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1"
TOD_SO="libfprint-2-tod-1-gxfp51a0.so"

if [[ $EUID -ne 0 ]]; then
	echo "Please run as root (sudo $0)" >&2
	exit 1
fi

echo "[1/6] Installing kernel module into DKMS (${DKMS_NAME}/${DKMS_VER})..."
rm -rf "${DKMS_SRC}"
mkdir -p "${DKMS_SRC}"
cp "${ROOT_DIR}/kernel/gxfp51a0.c" \
   "${ROOT_DIR}/kernel/gxfp51a0_uapi.h" \
   "${ROOT_DIR}/kernel/Makefile" \
   "${ROOT_DIR}/kernel/dkms.conf" \
   "${DKMS_SRC}/"

# Remove any previous DKMS registration cleanly
if dkms status -m "${DKMS_NAME}" -v "${DKMS_VER}" | grep -q "${DKMS_NAME}"; then
	dkms remove -m "${DKMS_NAME}" -v "${DKMS_VER}" --all || true
fi

# Unload manually insmod'd copy before DKMS install + modprobe
if lsmod | grep -q '^gxfp51a0 '; then
	rmmod gxfp51a0 || true
fi

dkms add -m "${DKMS_NAME}" -v "${DKMS_VER}"
dkms build -m "${DKMS_NAME}" -v "${DKMS_VER}"
dkms install -m "${DKMS_NAME}" -v "${DKMS_VER}"

echo "[2/6] Configuring module autoload (/etc/modules-load.d/gxfp51a0.conf)..."
echo "gxfp51a0" > /etc/modules-load.d/gxfp51a0.conf
modprobe gxfp51a0

echo "[3/6] Installing least-privilege udev rule..."
install -m 0644 "${ROOT_DIR}/udev/70-gxfp51a0.rules" /etc/udev/rules.d/70-gxfp51a0.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=misc --attr-match=dev || true

echo "[4/6] Installing libfprint-2-tod plugin (${TOD_DIR}/${TOD_SO})..."
install -d "${TOD_DIR}"
install -m 0755 "${ROOT_DIR}/tod-driver/build/${TOD_SO}" "${TOD_DIR}/${TOD_SO}"

echo "[5/6] Installing fprintd systemd drop-in..."
install -d /etc/systemd/system/fprintd.service.d
install -m 0644 "${ROOT_DIR}/systemd/gxfp51a0.conf" /etc/systemd/system/fprintd.service.d/gxfp51a0.conf
systemctl daemon-reload

echo "[6/6] Restarting fprintd.service..."
systemctl restart fprintd.service

echo ""
echo "Installation complete!"
echo "  DKMS status: $(dkms status -m "${DKMS_NAME}" -v "${DKMS_VER}")"
echo "  Device node: $(ls -l /dev/gxfp51a0)"
echo "  Verify with: fprintd-list \"\$USER\""
