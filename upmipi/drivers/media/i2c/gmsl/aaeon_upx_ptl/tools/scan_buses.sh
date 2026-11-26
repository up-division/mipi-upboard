#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
# Copyright (c) 2026 AAEON Technology Inc.
# Read-only: scan DesignWare I2C buses 0-5 and report which ones answer at 0x27 (MAX96724).
modprobe i2c-dev
for b in 0 1 2 3 4 5; do
	echo "== i2c-$b ($(cat /sys/bus/i2c/devices/i2c-$b/name))"
	i2cdetect -y -r $b | tail -n +2 | grep -vE '^[0-9a-f]0:( +--)+ *$'
done
