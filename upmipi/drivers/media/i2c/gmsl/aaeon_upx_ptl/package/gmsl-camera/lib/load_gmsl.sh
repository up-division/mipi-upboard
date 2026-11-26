#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
#
# load_gmsl.sh - load the GMSL (ISX031 + MAX9x) camera driver stack once per boot.
#
# Uses the modules in <package>/modules/$(uname -r). The stock Ubuntu IPU7
# modules are unloaded first (they are replaced by the patched ones).
# Never run this twice in the same boot: unloading the GMSL modules again
# can reset the system. Normally called by "gmsl_camera load".
set -e
ROOT="$(dirname "$(readlink -f "$0")")/.."
. "$ROOT/lib/common.sh"
M="$ROOT/modules/$(uname -r)"

if lsmod | grep -q '^max9x '; then
	echo "ERROR: GMSL drivers are already loaded in this boot. Reboot to load them again." >&2
	exit 1
fi
if ! modules_match "$M"; then
	echo "ERROR: no GMSL modules for kernel $(uname -r) in $M." >&2
	echo "       Next step: sudo gmsl_camera rebuild" >&2
	exit 1
fi

echo "== Unloading stock IPU7 modules"
for m in intel_ipu7_isys intel_ipu7 ipu_acpi ipu_acpi_pdata ipu_acpi_common isx031; do
	if lsmod | grep -q "^$m "; then rmmod "$m"; fi
done

echo "== Loading dependencies"
modprobe -a i2c-mux ipu_bridge v4l2_fwnode v4l2_async videobuf2_dma_sg videobuf2_v4l2 mc videodev

echo "== Loading GMSL modules"
for m in max9x isx031 ipu-acpi-common ipu-acpi-pdata ipu-acpi intel-ipu7; do
	insmod "$M/$m.ko"
done
# udev tries to autoload the stock (incompatible) isys when intel-ipu7 appears;
# let that attempt fail first, then insert ours, retrying if it raced.
udevadm settle
for i in 1 2 3 4 5; do
	lsmod | grep -q '^intel_ipu7_isys ' && break
	insmod "$M/intel-ipu7-isys.ko" 2>/dev/null || sleep 1
done
lsmod | grep -q '^intel_ipu7_isys ' || { echo "ERROR: intel-ipu7-isys failed to load" >&2; exit 1; }
echo "== GMSL modules loaded"
