#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
# Read-only GMSL diagnostics: scan I2C bus 0 and dump MAX96724 link/lock registers.
modprobe i2c-dev
echo "== I2C bus 0 scan"
i2cdetect -y -r 0

# MAX96724 uses 16-bit register addresses
rd() { i2ctransfer -f -y 0 w2@0x27 $(( $1 >> 8 )) $(( $1 & 0xff )) r1 2>&1; }

echo "== MAX96724 @0x27"
printf "chip id  0x000D = %s (expect 0xa2)\n" "$(rd 0x000d)"
printf "rev      0x004C = %s\n" "$(rd 0x004c)"
printf "LINK_EN  0x0006 = %s\n" "$(rd 0x0006)"
printf "lock A   0x001A = %s (bit3 = locked)\n" "$(rd 0x001a)"
printf "lock B   0x000A = %s\n" "$(rd 0x000a)"
printf "lock C   0x000B = %s\n" "$(rd 0x000b)"
printf "lock D   0x000C = %s\n" "$(rd 0x000c)"
printf "rate AB  0x0010 = %s\n" "$(rd 0x0010)"
printf "rate CD  0x0011 = %s\n" "$(rd 0x0011)"
