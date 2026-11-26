#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
# Stream from Capture 16 and, while streaming, read the serializer / deserializer
# status registers to see where the video stops. Read-only on the serdes.
D="$(dirname "$(readlink -f "$0")")"
OUT="$D/frames"; mkdir -p "$OUT"
M=/dev/media0
VDEV=$(media-ctl -d $M -e "Intel IPU7 ISYS Capture 16")

echo 'module max9x +p; module isx031 +p' > /sys/kernel/debug/dynamic_debug/control 2>/dev/null
modprobe i2c-dev
dmesg -C

DES_BUS=1
SER_BUS=22      # i2c mux channel for CRD2 link A
rd() { i2ctransfer -f -y $1 w2@$2 $(( $3 >> 8 )) $(( $3 & 0xff )) r1 2>&1; }
dump() {
	echo "-- MAX96717 serializer (bus $SER_BUS 0x44)"
	for r in 0x0002 0x0010 0x0110 0x0112 0x0308 0x0311 0x0318 0x0330 0x0331 0x0332 0x0333 0x02BE 0x02D3; do
		printf "  %s = %s\n" $r "$(rd $SER_BUS 0x44 $r)"
	done
	echo "-- MAX96724 deserializer (bus $DES_BUS 0x27)"
	for r in 0x0006 0x0010 0x001A 0x00F0 0x00F1 0x00F4 0x01DC 0x01FC 0x021C 0x023C 0x040B 0x08A0 0x08A2 0x08A3 0x08A4 0x090A 0x094A 0x098A 0x09CA 0x0415 0x0418 0x041B 0x041E 0x08CA 0x090B 0x090C 0x090D 0x090E 0x090F 0x0910 0x0911 0x0912 0x092D 0x08D0 0x08D1 0x08D2 0x08D3; do
		printf "  %s = %s\n" $r "$(rd $DES_BUS 0x27 $r)"
	done
}

if [ -n "$FIX_STREAM_ID" ]; then
	echo "== setting MAX96724 pipe stream IDs to 2 (0x00F0=0x62, 0x00F1=0xEA)"
	i2ctransfer -f -y $DES_BUS w3@0x27 0x00 0xf0 0x62
	i2ctransfer -f -y $DES_BUS w3@0x27 0x00 0xf1 0xea
fi
echo "== before streaming"; dump
rm -f "$OUT/frames.uyvy"
timeout 15 v4l2-ctl -d "$VDEV" --stream-mmap --stream-count=5 --stream-to="$OUT/frames.uyvy" > "$OUT/v4l2.log" 2>&1 &
sleep 4
echo "== while streaming"; dump
echo "-- packet counters sampled (0x08D0..0x08D3; changing = data flowing)"
for i in 1 2 3 4 5; do echo "  $(rd $DES_BUS 0x27 0x08D0) $(rd $DES_BUS 0x27 0x08D1) $(rd $DES_BUS 0x27 0x08D2) $(rd $DES_BUS 0x27 0x08D3)"; sleep 0.2; done
wait
echo "== v4l2-ctl"; tail -5 "$OUT/v4l2.log"
ls -l "$OUT/frames.uyvy"
FRAME=$((1920 * 1536 * 2))
if [ "$(stat -c %s "$OUT/frames.uyvy" 2>/dev/null || echo 0)" -ge $FRAME ]; then tail -c $FRAME "$OUT/frames.uyvy" > "$OUT/last.uyvy"; magick -size 1920x1536 -depth 8 uyvy:"$OUT/last.uyvy" "$OUT/last.png" && echo "== saved $OUT/last.png"; fi
echo "== kernel log"
dmesg | grep -vE 'CSI ALT|veth|br-|avahi' | tail -60
chown -R "${SUDO_USER:-$USER}": "$OUT"
