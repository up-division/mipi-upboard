#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
#
# install.sh - install the GMSL camera package (UP Xtreme PTL, ISX031 + MAX96724).
#
# Usage:
#   sudo ./install.sh              Install, ask whether to load the drivers at boot
#   sudo ./install.sh --autoload   Install and load the drivers at every boot
#   sudo ./install.sh --manual     Install; load the drivers by hand after each boot
#   ./install.sh --dry-run         Only run the checks; change nothing
#
# The drivers are built from src/ on this machine, for the running kernel.
# That needs the kernel headers, gcc and make, but no network connection.
#
# Installs to /opt/gmsl, the command /usr/local/bin/gmsl_camera and the
# systemd service gmsl-camera.service. Remove everything with ./uninstall.sh.

set -u
PKG="$(dirname "$(readlink -f "$0")")"
. "$PKG/lib/common.sh"

MODE=ask
DRY=0
for a in "$@"; do
	case "$a" in
		--autoload) MODE=on ;;
		--manual) MODE=off ;;
		--dry-run) DRY=1 ;;
		-h|--help) sed -n '5,17p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
		*) echo "Unknown option: $a (see --help)"; exit 1 ;;
	esac
done

abort() {
	echo
	echo "Installation stopped. Nothing was changed on this system."
	echo "Fix the problem marked [FAIL] above and run the installer again."
	exit 1
}

echo "GMSL camera package $GMSL_VERSION"
echo
echo "1/4 Checking the system"
[ $DRY -eq 1 ] || check_root || abort
check_platform || abort
check_secure_boot || abort
check_ipu || abort
check_acpi; [ $? -eq 1 ] && echo "         (continuing: the drivers can be installed before the BIOS is set up)"
check_deps || abort
if ! user_in_video_group; then
	warn "User ${SUDO_USER:-$USER} is not in the video group (needed to open cameras)."
	more "The installer will add it; log out and log in again afterwards."
fi

echo
echo "2/4 Checking the build tools for kernel $(uname -r)"
check_build_tools || abort

if [ $DRY -eq 1 ]; then
	echo
	echo "Dry run: all checks passed. Run 'sudo ./install.sh' to install."
	echo "The drivers will be built from source for kernel $(uname -r)."
	exit 0
fi

if [ "$MODE" = ask ]; then
	echo
	echo "Load the GMSL drivers automatically at every boot?"
	echo "  y = yes, cameras are ready after boot (recommended)"
	echo "  n = no, run 'sudo gmsl_camera load' after each boot"
	read -r -p "Auto-load at boot [Y/n]: " ans
	case "$ans" in n|N|no|NO) MODE=off ;; *) MODE=on ;; esac
fi

echo
echo "3/4 Installing to $GMSL_PREFIX"
if [ -d "$GMSL_PREFIX" ]; then
	warn "An older installation was found; it is replaced (settings are kept)."
	systemctl disable "$GMSL_SERVICE" >/dev/null 2>&1
fi
STAGE=$(mktemp -d) || abort
cp -a "$PKG/bin" "$PKG/lib" "$PKG/src" "$PKG/README.md" "$PKG/uninstall.sh" "$STAGE/"
build_modules "$STAGE/src" "$STAGE/modules/$(uname -r)" || { rm -rf "$STAGE"; abort; }
rm -rf "$GMSL_PREFIX"
mkdir -p "$GMSL_PREFIX" "$GMSL_ETC" "$GMSL_STATE"
cp -a "$STAGE/." "$GMSL_PREFIX/"
rm -rf "$STAGE"
chown -R root:root "$GMSL_PREFIX"
# The staging directory from mktemp is mode 700; make the install readable by all users.
chmod -R u=rwX,go=rX "$GMSL_PREFIX"
chmod 755 "$GMSL_PREFIX/bin/gmsl_camera.sh" "$GMSL_PREFIX/bin/gmsl_view.py" "$GMSL_PREFIX/lib/load_gmsl.sh"
ln -sf "$GMSL_PREFIX/bin/gmsl_camera.sh" /usr/local/bin/gmsl_camera
install -m 644 "$PKG/systemd/$GMSL_SERVICE" "/etc/systemd/system/$GMSL_SERVICE"
systemctl daemon-reload
if [ -n "${SUDO_USER:-}" ] && ! sudo -u "$SUDO_USER" /usr/local/bin/gmsl_camera status >/dev/null 2>&1; then
	fail "The installed command does not run as user $SUDO_USER."
	next "run 'gmsl_camera status' to see the error, or reinstall."
else
	ok "Files installed"
fi
if ! user_in_video_group && [ -n "${SUDO_USER:-}" ]; then
	usermod -aG video "$SUDO_USER" && ok "Added $SUDO_USER to the video group (log out and in again)"
fi

echo
echo "4/4 Boot auto-load"
if [ "$MODE" = on ]; then
	rm -f "$GMSL_ETC/disable" "$GMSL_STATE/loading"
	systemctl enable "$GMSL_SERVICE" >/dev/null 2>&1 && ok "Auto-load at boot: ON" ||
		{ fail "Could not enable $GMSL_SERVICE."; next "sudo gmsl_camera autoload on"; }
else
	systemctl disable "$GMSL_SERVICE" >/dev/null 2>&1
	ok "Auto-load at boot: OFF"
fi

echo
echo "Installation complete."
if lsmod | grep -q '^max9x '; then
	echo "GMSL drivers from an earlier manual load are running now; they stay in use"
	echo "until the next reboot."
fi
echo "Next steps:"
echo "  1. Reboot."
[ "$MODE" = on ] || echo "  2. After boot, run: sudo gmsl_camera load"
echo "  $([ "$MODE" = on ] && echo 2 || echo 3). Run 'gmsl_camera check', then 'gmsl_camera' to open cameras."
echo "Help: gmsl_camera --help, $GMSL_PREFIX/README.md"
