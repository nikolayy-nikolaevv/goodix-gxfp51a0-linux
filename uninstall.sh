#!/usr/bin/env bash
set -euo pipefail

DKMS_NAME="gxfp51a0"
DKMS_VER="1.0.0"
DKMS_SRC="/usr/src/${DKMS_NAME}-${DKMS_VER}"
TOD_SO="/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1/libfprint-2-tod-1-gxfp51a0.so"

if [[ $EUID -ne 0 ]]; then
	echo "Please run as root (sudo $0)" >&2
	exit 1
fi

echo "[1/5] Stopping fprintd and removing systemd drop-in..."
systemctl stop fprintd.service || true
rm -f /etc/systemd/system/fprintd.service.d/gxfp51a0.conf
rmdir --ignore-fail-on-non-empty /etc/systemd/system/fprintd.service.d 2>/dev/null || true
systemctl daemon-reload

echo "[2/5] Removing libfprint-2-tod plugin and PMK cache..."
rm -f "${TOD_SO}"
rm -f /var/lib/fprint/.gxfp51a0-pmk

echo "[3/5] Removing udev rule and module autoload config..."
rm -f /etc/udev/rules.d/70-gxfp51a0.rules
rm -f /etc/modules-load.d/gxfp51a0.conf
udevadm control --reload-rules || true

echo "[4/5] Unloading kernel module and removing DKMS package..."
if lsmod | grep -q '^gxfp51a0 '; then
	rmmod gxfp51a0 || true
fi
if dkms status -m "${DKMS_NAME}" -v "${DKMS_VER}" 2>/dev/null | grep -q "${DKMS_NAME}"; then
	dkms remove -m "${DKMS_NAME}" -v "${DKMS_VER}" --all || true
fi
rm -rf "${DKMS_SRC}"

echo "[5/5] Restarting fprintd.service..."
systemctl restart fprintd.service || true

echo "Clean uninstall complete."
