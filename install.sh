#!/bin/bash

set -e

device=$1

if [[ -z $device ]]; then
  echo "please provide device name. Usage \`install.sh [devicename]\`"
  exit 1
fi

pio run
scp .pio/build/ATtiny1616/firmware.hex $device:
scp decode_log.py $device:
ssh $device "pymcuprog -d attiny1616 -t uart -u /dev/serial0 erase"
ssh $device "systemctl restart battery-logger || true"
# Fuses aren't part of the .hex, so they have to be written separately (erase doesn't clear them).
# WDTCFG  (offset 0) = 0x09: watchdog on from reset with a 2 s period (same as setup() sets), locked, so a hang
#                            before setup() (e.g. in init() after a brown-out) still resets the chip.
# BODCFG  (offset 1) = 0x46: brown-out detection at 2.6 V, on while running, sampled while asleep. Without it the
#                            ATtiny can lock up when its supply sags slowly (e.g. a flat pack) and doesn't get a
#                            power-on reset when power comes back.
# --verify reads them back; pymcuprog resets the chip afterwards so they take effect.
ssh $device "pymcuprog -d attiny1616 -t uart -u /dev/serial0 write -m fuses -o 0 -l 0x09 0x46 --verify"
ssh $device "pymcuprog -d attiny1616 -t uart -u /dev/serial0 write -f firmware.hex"

echo "Installed on device."
