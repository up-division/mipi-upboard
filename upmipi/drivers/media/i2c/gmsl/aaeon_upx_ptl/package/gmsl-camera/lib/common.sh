# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
#
# common.sh - shared checks for the GMSL camera package (sourced, not executed).
#
# Every check prints one result line and, when something is wrong, a
# "Next step:" hint telling the user what to do. Checks return:
#   0 = OK, 1 = blocking problem, 2 = warning (can continue)

GMSL_VERSION="1.0.0"
GMSL_PREFIX=/opt/gmsl
GMSL_ETC=/etc/gmsl
GMSL_STATE=/var/lib/gmsl
GMSL_SERVICE=gmsl-camera.service
# Kernel modules in load order (paths relative to the module directory).
GMSL_MODULES="max9x.ko isx031.ko ipu-acpi-common.ko ipu-acpi-pdata.ko ipu-acpi.ko intel-ipu7.ko intel-ipu7-isys.ko"
# Packages needed at run time: command -> Ubuntu package.
GMSL_DEPS="media-ctl:v4l-utils v4l2-ctl:v4l-utils fuser:psmisc python3:python3 gst-inspect-1.0:gstreamer1.0-tools"

ok()   { printf "  [ OK ] %s\n" "$*"; }
warn() { printf "  [WARN] %s\n" "$*"; }
fail() { printf "  [FAIL] %s\n" "$*"; }
next() { printf "         Next step: %s\n" "$*"; }
more() { printf "         %s\n" "$*"; }

check_root() {
	[ "$(id -u)" -eq 0 ] && return 0
	fail "This needs root permissions."
	next "run the same command with sudo."
	return 1
}

check_platform() {
	local id="" ver=""
	if [ "$(uname -m)" != "x86_64" ]; then
		fail "Unsupported CPU architecture: $(uname -m) (x86_64 required)."
		return 1
	fi
	[ -r /etc/os-release ] && { id=$(. /etc/os-release; echo "$ID"); ver=$(. /etc/os-release; echo "$VERSION_ID"); }
	if [ "$id" != "ubuntu" ]; then
		fail "Unsupported operating system: ${id:-unknown} (Ubuntu required)."
		return 1
	fi
	ok "Ubuntu $ver, kernel $(uname -r)"
}

check_secure_boot() {
	local state
	if ! command -v mokutil >/dev/null; then
		warn "Cannot check Secure Boot (mokutil not installed)."
		more "If Secure Boot is enabled the unsigned GMSL modules will not load."
		return 2
	fi
	state=$(mokutil --sb-state 2>/dev/null)
	if echo "$state" | grep -q "SecureBoot enabled"; then
		fail "Secure Boot is enabled: the unsigned GMSL kernel modules cannot be loaded."
		next "disable Secure Boot in the BIOS setup (Security page), then run this again."
		return 1
	fi
	ok "Secure Boot disabled"
}

check_ipu() {
	if lspci -d 8086: -n 2>/dev/null | awk '$2 == "0480:"' | grep -q .; then
		ok "Intel IPU found ($(lspci -d 8086: 2>/dev/null | grep -m1 -i ' IPU' | sed 's/^[^ ]* //'))"
		return 0
	fi
	fail "Intel IPU (camera controller) not found on the PCI bus."
	next "this package is for UP Xtreme PTL. Check that the IPU is enabled in the BIOS."
	return 1
}

bios_hint() {
	more "Recommended BIOS settings (Advanced > Camera / MIPI configuration):"
	more "  Camera1 (adapter CRD1): INTC031M, I2C0, MIPI port 0, Rotation 0,   CPHY,"
	more "                          LaneUsed x4, PPR 2/4, I2C devices 27 / 44 / 58"
	more "  Camera2 (adapter CRD2): INTC031M, I2C1, MIPI port 2, Rotation 180, CPHY,"
	more "                          LaneUsed x4, PPR 2/4, I2C devices 27 / 44 / 54"
	more "  Both: No Control Logic. See README.md, section 'BIOS settings'."
}

check_acpi() {
	local n
	n=$(ls -d /sys/bus/acpi/devices/INTC031M:* 2>/dev/null | wc -l)
	if [ "$n" -eq 0 ]; then
		fail "No GMSL camera entry (ACPI INTC031M) is enabled in the BIOS."
		next "enable the cameras in the BIOS setup and reboot."
		bios_hint
		return 1
	fi
	if [ "$n" -lt 2 ]; then
		warn "Only $n GMSL camera entry (INTC031M) enabled in the BIOS (2 needed for CRD1 + CRD2)."
		bios_hint
		return 2
	fi
	ok "BIOS camera entries: $n x INTC031M"
}

check_deps() {
	local d cmd pkg missing=""
	for d in $GMSL_DEPS; do
		cmd=${d%%:*}; pkg=${d#*:}
		command -v "$cmd" >/dev/null || missing="$missing $pkg"
	done
	python3 -c 'import gi; gi.require_version("Gst", "1.0")' 2>/dev/null ||
		missing="$missing python3-gi gir1.2-gstreamer-1.0"
	if command -v gst-inspect-1.0 >/dev/null; then
		gst-inspect-1.0 v4l2src >/dev/null 2>&1 || missing="$missing gstreamer1.0-plugins-good"
		gst-inspect-1.0 textoverlay >/dev/null 2>&1 || missing="$missing gstreamer1.0-plugins-base"
		gst-inspect-1.0 autovideosink >/dev/null 2>&1 || missing="$missing gstreamer1.0-plugins-good"
	fi
	missing=$(echo $missing | tr ' ' '\n' | sort -u | tr '\n' ' ')
	if [ -n "${missing// /}" ]; then
		fail "Missing packages: $missing"
		next "connect to the network and run: sudo apt install $missing"
		return 1
	fi
	ok "Required packages installed"
}

# Kernel release a module was built for.
module_kernel() { modinfo -F vermagic "$1" 2>/dev/null | awk '{ print $1 }'; }

# Is DIR a complete module set for the running kernel?
modules_match() {
	local dir="$1" m
	for m in $GMSL_MODULES; do
		[ -f "$dir/$m" ] || return 1
		[ "$(module_kernel "$dir/$m")" = "$(uname -r)" ] || return 1
	done
}

# Compiler the running kernel was built with (e.g. x86_64-linux-gnu-gcc-15).
kernel_cc() {
	local conf major cc
	conf=/lib/modules/$(uname -r)/build/include/config/auto.conf
	major=$(sed -n 's/^CONFIG_GCC_VERSION=\([0-9]*\)[0-9][0-9][0-9][0-9]$/\1/p' "$conf" 2>/dev/null)
	[ -n "$major" ] || return 1
	for cc in "x86_64-linux-gnu-gcc-$major" "gcc-$major"; do
		command -v "$cc" >/dev/null && { echo "$cc"; return 0; }
	done
	echo "gcc-$major"
	return 1
}

# Can the modules be rebuilt here for the running kernel? Prints hints if not.
check_build_tools() {
	local cc
	if [ ! -d "/lib/modules/$(uname -r)/build" ]; then
		fail "Kernel headers for $(uname -r) are not installed."
		next "connect to the network and run: sudo apt install linux-headers-$(uname -r)"
		return 1
	fi
	if ! cc=$(kernel_cc); then
		fail "The compiler used by this kernel ($cc) is not installed."
		next "connect to the network and run: sudo apt install ${cc#x86_64-linux-gnu-} make"
		return 1
	fi
	command -v make >/dev/null || { fail "make is not installed."; next "sudo apt install make"; return 1; }
	ok "Build tools available ($cc, kernel headers $(uname -r))"
}

# Build the modules from SRC into OUT for the running kernel.
build_modules() {
	local src="$1" out="$2" tmp cc rc
	cc=$(kernel_cc) || return 1
	tmp=$(mktemp -d) || return 1
	cp -a "$src/." "$tmp/"
	echo "  Building the GMSL modules for $(uname -r) (this takes about a minute)..."
	make -C "$tmp" CC="$cc" -j"$(nproc)" > "$tmp/build.log" 2>&1
	rc=$?
	if [ $rc -ne 0 ]; then
		fail "Building the modules failed."
		more "Last lines of the build log:"
		tail -15 "$tmp/build.log" | sed 's/^/           /'
		next "this kernel may not be compatible with these drivers. Boot a supported kernel"
		more "           from the GRUB menu (Advanced options); see README.md."
		rm -rf "$tmp"
		return 1
	fi
	mkdir -p "$out"
	find "$tmp" -name '*.ko' -exec cp {} "$out/" \;
	rm -rf "$tmp"
	modules_match "$out" || { fail "The built modules are incomplete."; return 1; }
	ok "Modules built for $(uname -r)"
}

autoload_enabled() { systemctl is-enabled "$GMSL_SERVICE" >/dev/null 2>&1; }

user_in_video_group() {
	local u="${SUDO_USER:-$USER}"
	[ "$u" = "root" ] && return 0
	id -nG "$u" 2>/dev/null | tr ' ' '\n' | grep -qx video
}
