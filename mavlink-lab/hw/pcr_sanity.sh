#!/bin/bash
# Flash the already-built tx/rx, bridge up, visit each MLINK rate and print the per-packet-CR counters.
# usage: pcr_sanity.sh TXCOM RXCOM [noflash]
cd "$(dirname "$0")/../.."
TX=$1; RX=$2
if [ "$3" != noflash ]; then bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1; fi
cd mavlink-lab
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
python hw/pin_rate.py -1 > /dev/null
for i in $(seq 120); do grep -aq 'air #RX .*cs=0 ' hw/bridge.log && break; sleep 1; done
echo "# link up after ${i}s"
for r in 10 11 12 13; do
  python hw/pin_rate.py $r > /dev/null
  for i in $(seq 60); do grep -a 'air #RX ' hw/bridge.log | tail -1 | grep -q "cs=0 rate=$r " && break; sleep 1; done
  sleep 25
  echo "== rate $r"
  grep -a 'air #RX ' hw/bridge.log | tail -1 | cut -c1-200
  grep -a '#RXD' hw/bridge.log | tail -1 | cut -c1-200
  grep -a '#RXP' hw/bridge.log | tail -1
  grep -a '#TXP' hw/bridge.log | tail -1
  grep -a 'gnd #TX ' hw/bridge.log | tail -1 | cut -c1-200
done
python hw/pin_rate.py 10 > /dev/null
