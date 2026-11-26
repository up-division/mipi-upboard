#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
#
# make_package.sh - build gmsl-camera-<version>.tar.gz from ../driver and the
# package files in ./gmsl-camera. Does not touch ../driver.
#
# The tarball carries source only; install.sh builds the modules on the
# target machine for its own kernel.
set -eu
HERE="$(dirname "$(readlink -f "$0")")"
BUILD="${1:-$HERE/../driver}"
. "$HERE/gmsl-camera/lib/common.sh"
OUT="$HERE/out"
STAGE="$OUT/gmsl-camera"

rm -rf "$OUT"; mkdir -p "$STAGE"
cp -a "$HERE/gmsl-camera/." "$STAGE/"
find "$STAGE" -name __pycache__ -prune -exec rm -rf {} +

# Source only (no build products).
mkdir -p "$STAGE/src"
(cd "$BUILD" && find . -type f ! -name '*.o' ! -name '*.ko' ! -name '*.mod' ! -name '*.mod.c' \
	! -name '.*.cmd' ! -name 'Module.symvers' ! -name 'modules.order' -print0 |
	cpio -0pdm --quiet "$STAGE/src")

chmod 755 "$STAGE"/install.sh "$STAGE"/uninstall.sh "$STAGE"/bin/* "$STAGE"/lib/load_gmsl.sh
chmod 644 "$STAGE"/lib/common.sh
TAR="gmsl-camera-$GMSL_VERSION.tar.gz"
tar -C "$OUT" --owner=0 --group=0 -czf "$OUT/$TAR" gmsl-camera
(cd "$OUT" && sha256sum "$TAR" > "$TAR.sha256")
echo "Built $OUT/$TAR (source only, $(du -h "$OUT/$TAR" | cut -f1))"
