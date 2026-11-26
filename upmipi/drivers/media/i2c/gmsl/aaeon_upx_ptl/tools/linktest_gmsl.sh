#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
# Temporarily enable all 4 MAX96724 GMSL2 links and poll lock at 6G and 3G.
# Only touches deserializer registers; a reboot restores everything.
BUS=${1:-0}
modprobe i2c-dev
echo "== I2C bus $BUS"; i2cdetect -y -r $BUS
rd() { i2ctransfer -f -y $BUS w2@0x27 $(( $1 >> 8 )) $(( $1 & 0xff )) r1; }
wr() { i2ctransfer -f -y $BUS w3@0x27 $(( $1 >> 8 )) $(( $1 & 0xff )) $2; }

locks() {
	for l in A:0x001a B:0x000a C:0x000b D:0x000c; do
		v=$(rd ${l#*:})
		printf "  link %s reg=%s %s\n" "${l%%:*}" "$v" "$(( v & 0x08 )) " | sed 's/ 8 $/ LOCKED/;s/ 0 $/ -/'
	done
}

for rate in 6G:0x22 3G:0x11; do
	echo "== GMSL2 ${rate%%:*}"
	wr 0x0010 ${rate#*:}
	wr 0x0011 ${rate#*:}
	wr 0x0006 0xff          # GMSL2 on all links, all links enabled
	wr 0x0018 0x0f          # one-shot reset of links A-D
	sleep 1.5
	locks
done

echo "== restore (links disabled, 6G)"
wr 0x0006 0xf0
wr 0x0010 0x22
wr 0x0011 0x22
