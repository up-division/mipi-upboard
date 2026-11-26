#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
#
# uninstall.sh - remove the GMSL camera package.
#
# Usage: sudo ./uninstall.sh   (also installed as /opt/gmsl/uninstall.sh)
#
# Removes /opt/gmsl, /usr/local/bin/gmsl_camera, /etc/gmsl, /var/lib/gmsl and
# gmsl-camera.service. Drivers that are loaded now stay loaded until the next
# reboot: they are not unloaded, because unloading them can reset the system.

set -u
if [ "$(id -u)" -ne 0 ]; then
	echo "This needs root permissions. Next step: sudo $0"
	exit 1
fi

read -r -p "Remove the GMSL camera package? [y/N]: " ans
case "$ans" in y|Y|yes|YES) ;; *) echo "Nothing removed."; exit 0 ;; esac

SERVICE=gmsl-camera.service
systemctl disable "$SERVICE" >/dev/null 2>&1
rm -f "/etc/systemd/system/$SERVICE"
systemctl daemon-reload
echo "  [ OK ] Boot auto-load service removed"

rm -f /usr/local/bin/gmsl_camera
rm -rf /opt/gmsl /etc/gmsl /var/lib/gmsl
echo "  [ OK ] Files removed"

echo
echo "Uninstall complete."
if lsmod | grep -q '^max9x '; then
	echo "The GMSL drivers are still running in this boot."
fi
echo "Next step: reboot to return to the stock Ubuntu camera drivers."
