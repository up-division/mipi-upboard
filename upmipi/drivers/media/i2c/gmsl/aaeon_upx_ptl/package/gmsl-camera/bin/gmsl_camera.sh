#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
#
# gmsl_camera - list and open the GMSL (ISX031) cameras on UP Xtreme PTL.
#
# Usage:
#   gmsl_camera                      Interactive menu (list cameras, pick one or all)
#   gmsl_camera list                 List the cameras that can be opened
#   gmsl_camera all                  Open every camera, each in its own window
#   gmsl_camera 1 [3 ...]            Open the given camera number(s) (see "list")
#   gmsl_camera check                Check drivers, deserializers and every GMSL link
#   gmsl_camera status               Show installation and boot auto-load state
#   gmsl_camera doctor               Run every check and save a report for support
#   sudo gmsl_camera load            Load the GMSL drivers (once per boot)
#   sudo gmsl_camera autoload on|off Load the drivers automatically at boot, or not
#   sudo gmsl_camera rebuild         Rebuild the drivers for the running kernel
#
# Hot-plug: a camera that was connected when the drivers were loaded can be
# unplugged and plugged in again; close and reopen its window afterwards.
# A camera plugged into a link that was empty at load time is reported as
# "new": reboot (and load the drivers) to use it.
#
# Do not load the drivers a second time in the same boot: unloading these
# modules can reset the system. Open cameras as a normal user, not with sudo.
#
# Environment overrides (mainly for testing):
#   GMSL_SINK=fakesink   Video sink to use instead of autovideosink
#   GMSL_FRAMES=N        Stop after N frames per camera (default: run until closed)
#   GMSL_OVERVIEW=0      Do not show all windows (Super key view) when opening
#                        more than one camera

set -u

DIR="$(dirname "$(readlink -f "$0")")"
ROOT="$(readlink -f "$DIR/..")"
PROG="$(basename "$0")"
. "$ROOT/lib/common.sh"
MEDIA=/dev/media0
FMT="UYVY8_1X16/1920x1536 field:none"
WIDTH=1920
HEIGHT=1536
SINK="${GMSL_SINK:-autovideosink}"
FRAMES="${GMSL_FRAMES:-}"

# Camera table filled by discover_cameras(), one entry per camera:
# "label|sensor|serializer|deserializer|des_pad|csi2|csi2_pad|capture|video_node"
CAMERAS=()

die() { echo "ERROR: $*" >&2; exit 1; }

# Print the remote end ("name":pad) of the first link leaving ENTITY:PAD.
remote_of() {
	media-ctl -d "$MEDIA" -p 2>/dev/null | awk -v ent="$1" -v pad="pad$2:" '
		/^- entity [0-9]+: / {
			cur = $0
			sub(/^- entity [0-9]+: /, "", cur)
			sub(/ \([0-9]+ pads?,.*$/, "", cur)
			inpad = 0
			next
		}
		/^\tpad[0-9]+:/ { inpad = (cur == ent && $1 == pad); next }
		inpad && /-> "/ {
			match($0, /-> "[^"]+":[0-9]+/)
			print substr($0, RSTART + 3, RLENGTH - 3)
			exit
		}'
}

remote_name() { local r; r="$(remote_of "$1" "$2")"; r="${r%:*}"; echo "${r//\"/}"; }
remote_pad()  { local r; r="$(remote_of "$1" "$2")"; echo "${r##*:}"; }

drivers_loaded() { lsmod | grep -q '^max9x ' && lsmod | grep -q '^intel_ipu7_isys '; }

# Sysfs directory of the i2c device behind a media entity (e.g. "max9x c").
entity_sysfs_dev() {
	local s
	for s in /sys/class/video4linux/v4l-subdev*; do
		[ "$(cat "$s/name" 2>/dev/null)" = "$1" ] && { readlink -f "$s/device"; return; }
	done
}

# Print the hot-plug state of GMSL link LINK (0-3) of deserializer DES:
#   connected | disconnected | new | empty | unknown
# Uses the driver's hotplug_status file only. Do NOT read link-lock_N: in the
# original max9x driver reading it dereferences a bad pointer and panics the
# kernel. Drivers without hotplug_status report "unknown".
link_status() {
	local dev state
	dev=$(entity_sysfs_dev "$1")
	[ -n "$dev" ] && [ -r "$dev/hotplug_status" ] || { echo "unknown"; return; }
	state=$(awk -v l="$2" '$1 == l { print $2 }' "$dev/hotplug_status" 2>/dev/null)
	case "$state" in
		connected|disconnected|new|empty) echo "$state" ;;
		*) echo "unknown" ;;
	esac
}

link_letter() { printf "\\x$(printf %x $((65 + $1)))"; }

# Deserializer entities ("max9x a", "max9x c", ...): the MAX96724s on the IPU CSI ports.
deserializers() {
	media-ctl -d "$MEDIA" -p 2>/dev/null |
		sed -n 's/^- entity [0-9]*: \(max9x [a-z]\) (.*/\1/p' | sort
}

# Print a hint for every link where a camera was plugged in after loading.
# "max9x c A B" for every deserializer with links in state "new", one per line.
new_links() {
	local des link links
	while read -r des; do
		[ -n "$des" ] || continue
		links=""
		for link in 0 1 2 3; do
			[ "$(link_status "$des" "$link")" = "new" ] && links+=" $(link_letter "$link")"
		done
		[ -n "$links" ] && echo "$des link$links"
	done <<< "$(deserializers)"
}

reboot_hint() {
	if autoload_enabled; then
		echo "reboot (the drivers load automatically at boot)."
	else
		echo "reboot, then run: sudo $PROG load"
	fi
}

report_new_cameras() {
	local found
	found=$(new_links)
	[ -n "$found" ] || return 0
	echo "NOTE: camera(s) plugged in after the drivers were loaded:"
	echo "$found" | sed 's/^/        /'
	echo "      Next step to use them: $(reboot_hint)"
}

# Next step when no camera can be opened.
no_camera_hint() {
	if [ -n "$(new_links)" ]; then
		echo "Next step: $(reboot_hint)"
	else
		echo "Next step: plug the cameras back in, wait 2-3 s and try again;"
		echo "           check the cables and the adapter 12 V power ('$PROG check')."
	fi
}

# Number of cameras that can be opened now.
usable_cameras() {
	local c n=0
	for c in "${CAMERAS[@]}"; do
		[ "$(camera_status "$c")" != "disconnected" ] && n=$((n + 1))
	done
	echo $n
}

status_hint() {
	case "$1" in
		disconnected) echo "(camera unplugged: plug it in and wait 2-3 s)" ;;
		new)          echo "(camera plugged in after loading: reboot to use it)" ;;
		empty)        echo "(no camera: check the cable / FAKRA connector)" ;;
	esac
}

# Check everything needed to open cameras. Returns non-zero on a blocking problem.
check_system() {
	local missing=0 m des dev link n=0 c ready="" st
	echo "Drivers:"
	for m in intel_ipu7_isys max9x isx031; do
		if lsmod | grep -q "^$m "; then
			printf "  %-16s loaded\n" "$m"
		else
			printf "  %-16s NOT loaded\n" "$m"
			missing=1
		fi
	done
	if [ $missing -ne 0 ]; then
		echo "  Next step: sudo $PROG load"
		return 1
	fi

	echo "Deserializers (MAX96724) and GMSL links:"
	while read -r des; do
		[ -n "$des" ] || continue
		n=$((n + 1))
		dev=$(entity_sysfs_dev "$des")
		printf "  %-8s (i2c %s)\n" "$des" "${dev##*/}"
		for link in 0 1 2 3; do
			st=$(link_status "$des" "$link")
			printf "    link %s: %-12s %s\n" "$(link_letter "$link")" "$st" "$(status_hint "$st")"
		done
	done <<< "$(deserializers)"
	if [ $n -eq 0 ]; then
		echo "  none found."
		echo "  Next step: check the adapter board 12 V power, the BIOS camera settings"
		echo "             and run '$PROG doctor'."
		return 1
	fi
	[ $n -ge 2 ] || echo "  WARNING: only $n deserializer found (2 expected)."

	report_new_cameras
	discover_cameras
	for c in "${CAMERAS[@]}"; do
		[ "$(camera_status "$c")" = "disconnected" ] || ready+="$(field "$c" 1) "
	done
	echo "Cameras ready to open: ${ready:-none}"
	return 0
}

# Final checks for the cameras about to be opened.
preflight() {
	local c pids
	[ "$(id -u)" -ne 0 ] || [ -n "${GMSL_SINK:-}" ] ||
		echo "WARNING: opening cameras with sudo may fail to show windows; run without sudo."
	if [ "$SINK" = "autovideosink" ] && [ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
		die "No graphical desktop found (DISPLAY is not set).
Next step: run this from a terminal on the desktop, not over plain SSH."
	fi
	[ -r "$MEDIA" ] && [ -w "$MEDIA" ] || die "No permission to use $MEDIA.
Next step: sudo usermod -aG video $USER   then log out and log in again."
	for c in "$@"; do
		[ "$(camera_status "$c")" = "disconnected" ] &&
			die "$(field "$c" 1) ($(field "$c" 2)) is disconnected. Plug it in, wait a few seconds and try again."
		if pids=$(fuser "$(field "$c" 9)" 2>/dev/null) && [ -n "${pids// /}" ]; then
			echo "ERROR: $(field "$c" 1) ($(field "$c" 9)) is already in use by:" >&2
			ps -o pid=,comm= -p $pids | sed 's/^/         /' >&2
			die "Next step: close that window, or run: kill$pids"
		fi
	done
	return 0
}

# Walk the media graph from every ISX031 sensor to its capture video node.
# Sensors are named "isx031 <link>-<csi port>"; order them by port, then link.
discover_cameras() {
	CAMERAS=()
	[ -e "$MEDIA" ] || return
	local sensors
	sensors=$(media-ctl -d "$MEDIA" -p 2>/dev/null |
		sed -n 's/^- entity [0-9]*: \(isx031 [^ ]*\) (.*/\1/p' |
		awk '{ split($2, p, "-"); print p[2] " " p[1] " " $0 }' | sort | cut -d' ' -f3-)
	local sensor
	while read -r sensor; do
		[ -n "$sensor" ] || continue
		local ser des des_pad csi2 link csi2_pad capture vnode
		ser=$(remote_name "$sensor" 0)
		des=$(remote_name "$ser" 1)
		des_pad=$(remote_pad "$ser" 1)
		csi2=$(remote_name "$des" 0)
		[ -n "$ser" ] && [ -n "$des" ] && [ -n "$csi2" ] || continue
		# MAX96724 pads 0-3 are CSI outputs, 4-7 are GMSL links A-D.
		link=$((des_pad - 4))
		csi2_pad=$((1 + link))
		capture=$(remote_name "$csi2" "$csi2_pad")
		[ -n "$capture" ] || continue
		vnode=$(media-ctl -d "$MEDIA" -e "$capture" 2>/dev/null)
		CAMERAS+=("CAM$(( ${#CAMERAS[@]} + 1 ))|$sensor|$ser|$des|$des_pad|$csi2|$csi2_pad|$capture|$vnode")
	done <<< "$sensors"
}

field() { echo "$1" | cut -d'|' -f"$2"; }

list_cameras() {
	discover_cameras
	if [ ${#CAMERAS[@]} -eq 0 ]; then
		if drivers_loaded; then
			echo "No GMSL cameras found. Check the camera cables, power and BIOS settings."
		else
			echo "GMSL drivers are not loaded. Next step: sudo $PROG load"
		fi
		return 1
	fi
	echo "GMSL cameras (hot-plug: plug or unplug a camera, then run 'list' again):"
	printf "  %-4s  %-6s  %-12s  %-6s  %-14s  %-14s  %s\n" \
		"No." "Name" "Sensor" "Link" "Deserializer" "Status" "Video node"
	local i=1 c
	for c in "${CAMERAS[@]}"; do
		printf "  %-4s  %-6s  %-12s  %-6s  %-14s  %-14s  %s\n" "$i" "$(field "$c" 1)" "$(field "$c" 2)" \
			"$(link_letter $(( $(field "$c" 5) - 4 )))" "$(field "$c" 4)" \
			"$(camera_status "$c")" "$(field "$c" 9)"
		i=$((i + 1))
	done
	report_new_cameras
	return 0
}

camera_status() { link_status "$(field "$1" 4)" $(( $(field "$1" 5) - 4 )); }

# Set formats along the pipeline of one camera and enable its capture link.
configure_camera() {
	local c="$1"
	local sensor ser des des_pad csi2 csi2_pad capture vnode
	sensor=$(field "$c" 2); ser=$(field "$c" 3); des=$(field "$c" 4); des_pad=$(field "$c" 5)
	csi2=$(field "$c" 6); csi2_pad=$(field "$c" 7); capture=$(field "$c" 8); vnode=$(field "$c" 9)

	media-ctl -d "$MEDIA" -l "\"$csi2\":$csi2_pad -> \"$capture\":0 [1]" || return 1
	media-ctl -d "$MEDIA" -V "\"$sensor\":0 [fmt:$FMT]" &&
	media-ctl -d "$MEDIA" -V "\"$ser\":0 [fmt:$FMT]" &&
	media-ctl -d "$MEDIA" -V "\"$ser\":1 [fmt:$FMT]" &&
	media-ctl -d "$MEDIA" -V "\"$des\":$des_pad [fmt:$FMT]" &&
	media-ctl -d "$MEDIA" -V "\"$des\":0 [fmt:$FMT]" &&
	media-ctl -d "$MEDIA" -V "\"$csi2\":0 [fmt:$FMT]" &&
	media-ctl -d "$MEDIA" -V "\"$csi2\":$csi2_pad [fmt:$FMT]" || return 1
	v4l2-ctl -d "$vnode" --set-fmt-video=width=$WIDTH,height=$HEIGHT,pixelformat=UYVY >/dev/null || return 1
}

# Show every open window side by side, as the Super (Windows) key does.
# GNOME: activate the Activities overview over D-Bus (works on Wayland);
# other X11 desktops: press Super with xdotool if it is installed.
show_all_windows() {
	[ "${GMSL_OVERVIEW:-1}" != 0 ] && [ "$SINK" = "autovideosink" ] || return 0
	sleep 2	# let the windows appear first
	gdbus call --session --dest org.gnome.Shell --object-path /org/gnome/Shell \
		--method org.freedesktop.DBus.Properties.Set org.gnome.Shell OverviewActive "<true>" \
		>/dev/null 2>&1 && return 0
	[ -n "${DISPLAY:-}" ] && command -v xdotool >/dev/null && xdotool key super && return 0
	echo "Tip: press the Super (Windows) key to see all camera windows."
}

# Open the selected cameras, each in its own window with a live FPS overlay
# (see gmsl_view.py), and wait until all are closed.
open_cameras() {
	local sel=("$@") c pids=()
	preflight "${sel[@]}"
	for c in "${sel[@]}"; do
		configure_camera "$c" || die "Failed to configure $(field "$c" 1) ($(field "$c" 2)).
Next step: run '$PROG check'; if the camera was replugged, wait 2-3 s and retry, else reboot."
	done

	for c in "${sel[@]}"; do
		echo "Opening $(field "$c" 1) ($(field "$c" 2), $(field "$c" 9))."
		python3 -I "$DIR/gmsl_view.py" --device "$(field "$c" 9)" \
			--label "$(field "$c" 1)  $(field "$c" 2)" --sink "$SINK" ${FRAMES:+--frames "$FRAMES"} &
		pids+=($!)
	done
	echo "Close the window(s) or press Ctrl-C to stop."
	[ ${#pids[@]} -gt 1 ] && show_all_windows
	trap 'kill "${pids[@]}" 2>/dev/null' INT TERM

	local rc=0 p r
	for p in "${pids[@]}"; do
		wait "$p"; r=$?
		[ $r -gt $rc ] && rc=$r
	done
	if [ $rc -eq 3 ]; then
		echo "Next step: a camera delivered no image. Check its cable, then run '$PROG check'."
		echo "           If the problem stays, run '$PROG doctor' and send the report."
	elif [ $rc -ne 0 ]; then
		echo "Next step: run '$PROG check'. If the problem stays, run '$PROG doctor'."
	fi
	return $rc
}

# Wait until the number of detected sensors is stable.
wait_cameras() {
	echo "Waiting for the cameras to be detected (up to 60 s)..."
	local n=0 last=-1 stable=0
	for _ in $(seq 1 60); do
		sleep 1
		n=$(media-ctl -d "$MEDIA" -p 2>/dev/null | grep -c '^- entity [0-9]*: isx031 ')
		if [ "$n" -gt 0 ] && [ "$n" -eq "$last" ]; then
			stable=$((stable + 1))
			[ $stable -ge 5 ] && break
		else
			stable=0
		fi
		last=$n
	done
	echo "Detected $n camera(s)."
}

# load [--boot]: --boot is used by the systemd service at start-up.
load_drivers() {
	local boot=0 flag="$GMSL_STATE/loading"
	[ "${1:-}" = "--boot" ] && boot=1
	[ "$(id -u)" -eq 0 ] || die "Loading drivers needs root. Next step: sudo $PROG load"
	if lsmod | grep -q '^max9x '; then
		echo "GMSL drivers are already loaded in this boot; not loading them again."
		echo "If cameras are missing, reboot and load once more."
		return 0
	fi
	if [ $boot -eq 1 ] && [ -e "$flag" ]; then
		echo "Skipping auto-load: the previous driver load did not finish (the system may"
		echo "have hung or reset). Load manually with 'sudo $PROG load' to retry;"
		echo "a successful manual load re-enables auto-load at boot."
		return 0
	fi
	if ! modules_match "$ROOT/modules/$(uname -r)"; then
		echo "ERROR: no GMSL drivers for the running kernel $(uname -r)." >&2
		echo "Next step: sudo $PROG rebuild" >&2
		return 1
	fi
	mkdir -p "$GMSL_STATE"
	touch "$flag"; sync
	echo "Loading GMSL drivers..."
	if ! "$ROOT/lib/load_gmsl.sh" > "$GMSL_STATE/load.log" 2>&1; then
		rm -f "$flag"
		tail -5 "$GMSL_STATE/load.log" | sed 's/^/  /' >&2
		die "Driver loading failed.
Next step: reboot and try again. If it fails again, run '$PROG doctor' and send the report."
	fi
	wait_cameras
	rm -f "$flag"; sync
	if ! deserializers | grep -q .; then
		echo "Next step: no MAX96724 deserializer was found. Check the adapter board 12 V"
		echo "           power and the BIOS camera settings, then reboot."
		bios_hint
		return 0
	fi
	[ $boot -eq 1 ] || list_cameras
	return 0
}

rebuild_drivers() {
	check_root || exit 1
	check_build_tools || exit 1
	build_modules "$ROOT/src" "$ROOT/modules/$(uname -r)" || exit 1
	echo "Done. Next step: reboot (auto-load) or run: sudo $PROG load"
}

set_autoload() {
	check_root || exit 1
	case "${1:-}" in
		on)
			rm -f "$GMSL_ETC/disable" "$GMSL_STATE/loading"
			systemctl enable "$GMSL_SERVICE" >/dev/null 2>&1 || die "Cannot enable $GMSL_SERVICE."
			echo "Auto-load at boot: ON (takes effect at the next boot)." ;;
		off)
			systemctl disable "$GMSL_SERVICE" >/dev/null 2>&1
			echo "Auto-load at boot: OFF. After each boot run: sudo $PROG load" ;;
		*) die "Usage: sudo $PROG autoload on|off" ;;
	esac
}

show_status() {
	echo "GMSL camera package $GMSL_VERSION in $ROOT"
	echo "  Kernel:            $(uname -r)"
	if modules_match "$ROOT/modules/$(uname -r)"; then
		echo "  Drivers for it:    yes"
	else
		echo "  Drivers for it:    NO  (Next step: sudo $PROG rebuild)"
	fi
	if autoload_enabled; then echo "  Auto-load at boot: on"; else echo "  Auto-load at boot: off"; fi
	[ -e "$GMSL_ETC/disable" ] && echo "  NOTE: $GMSL_ETC/disable exists, auto-load is skipped."
	[ -e "$GMSL_STATE/loading" ] && ! drivers_loaded &&
		echo "  NOTE: the last load did not finish; auto-load is skipped until 'sudo $PROG load' succeeds."
	if drivers_loaded; then
		echo "  Drivers loaded:    yes"
	else
		echo "  Drivers loaded:    no  (Next step: sudo $PROG load)"
	fi
	return 0
}

# Run every check and save a report for support.
doctor() {
	local u="${SUDO_USER:-$USER}" home report
	home=$(getent passwd "$u" | cut -d: -f6)
	report="${home:-/tmp}/gmsl-report.txt"
	{
		echo "=== GMSL camera report $(date '+%F %T')"
		echo "=== System"
		check_platform; check_secure_boot; check_ipu; check_acpi; check_deps
		if user_in_video_group; then
			ok "User $u is in the video group"
		else
			warn "User $u is not in the video group."
			next "sudo usermod -aG video $u, then log out and log in again"
		fi
		echo "=== Package"; show_status
		echo "=== Cameras"; check_system; list_cameras
		echo "=== Media graph"; media-ctl -d "$MEDIA" -p 2>&1 | grep -E '^- entity|-> ' | head -80
		echo "=== Last driver load"; cat "$GMSL_STATE/load.log" 2>/dev/null
		echo "=== Kernel log"
		if dmesg >/dev/null 2>&1; then
			dmesg | grep -iE 'ipu|max9|isx031|serdes' | tail -80
		else
			echo "(not readable: run 'sudo $PROG doctor' to include the kernel log)"
		fi
	} 2>&1 | tee "$report"
	[ -n "${SUDO_USER:-}" ] && chown "$u": "$report" 2>/dev/null
	echo
	echo "Report saved to $report"
	echo "Next step: send this file to your support contact if the problem stays."
}

# Turn user selections (numbers or "all") into table entries.
select_cameras() {
	local out=() arg
	for arg in "$@"; do
		if [ "$arg" = "all" ]; then
			local c
			for c in "${CAMERAS[@]}"; do
				# "unknown" = driver without hot-plug support: treat as usable
				[ "$(camera_status "$c")" != "disconnected" ] && out+=("$c")
			done
			[ ${#out[@]} -gt 0 ] || { echo "No camera can be opened now."; no_camera_hint; exit 1; }
			break
		fi
		[[ "$arg" =~ ^[0-9]+$ ]] && [ "$arg" -ge 1 ] && [ "$arg" -le ${#CAMERAS[@]} ] ||
			die "Invalid camera number: $arg (valid: 1-${#CAMERAS[@]} or all)"
		out+=("${CAMERAS[$((arg - 1))]}")
	done
	SELECTED=("${out[@]}")
}

interactive_menu() {
	list_cameras || exit 1
	if [ "$(usable_cameras)" -eq 0 ]; then
		echo
		echo "No camera can be opened now."
		no_camera_hint
		exit 1
	fi
	echo
	echo "Enter a camera number, several numbers separated by spaces, 'a' for all cameras,"
	echo "or 'q' to quit."
	local answer
	read -r -p "Select camera(s): " answer
	case "$answer" in
		q|Q|"") exit 0 ;;
		a|A|all) select_cameras all ;;
		*) select_cameras $answer ;;
	esac
	open_cameras "${SELECTED[@]}"
}

main() {
	local args=() a
	for a in "$@"; do
		case "$a" in
			-h|--help) sed -n '5,32p' "$(readlink -f "$0")" | sed 's/^# \{0,1\}//'; exit 0 ;;
			*) args+=("$a") ;;
		esac
	done

	case "${args[0]:-}" in
		load) load_drivers "${args[1]:-}"; exit ;;
		rebuild) rebuild_drivers; exit ;;
		autoload) set_autoload "${args[1]:-}"; exit ;;
		status) show_status; exit ;;
		doctor) doctor; exit ;;
		list) list_cameras; exit ;;
		check) check_system; exit ;;
		"") interactive_menu; exit ;;
	esac

	drivers_loaded || die "GMSL drivers are not loaded. Next step: sudo $PROG load"
	discover_cameras
	[ ${#CAMERAS[@]} -gt 0 ] || { list_cameras; exit 1; }
	report_new_cameras
	select_cameras "${args[@]}"
	open_cameras "${SELECTED[@]}"
}

main "$@"
