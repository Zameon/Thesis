#!/bin/bash
hexdump -n 4 -e '4/1 "%02x "' /sys/class/i2c-dev/i2c-1/device/of_node/clock-frequency | awk '{printf "0x%s%s%s%s\n", $1, $2, $3, $4}' | xargs printf "%d\n"