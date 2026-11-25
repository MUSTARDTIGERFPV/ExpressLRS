#!/bin/bash
# Print the /dev/ttyUSB* of each SuperP by ESP32 MAC (COM/tty numbers move; MACs don't).
#   TX  64:b7:08:8b:ec:b4      RX  64:b7:08:8b:ab:30
cd "$(dirname "$0")/../.."
for p in /dev/ttyUSB* /dev/ttyACM*; do
  [ -e "$p" ] || continue
  mac=$(python3 src/python/external/esptool/esptool.py --port "$p" --after hard_reset read_mac 2>/dev/null | grep -m1 MAC | awk '{print $2}')
  case "$mac" in 64:b7:08:8b:ec:b4) echo "TX $p";; 64:b7:08:8b:ab:30) echo "RX $p";; *) echo "?? $p $mac";; esac
done
