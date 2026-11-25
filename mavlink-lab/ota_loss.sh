#!/bin/bash
# OTA scorecards under injected loss (both directions, applied by the TX: hw/set_loss.py) on a pinned MLINK rate.
# usage: ota_loss.sh TAG RATE "LOSSES" "PROFILES"     e.g. ota_loss.sh loss1 10 "10 20 30" "light mp"
cd "$(dirname "$0")"
TAG=$1; RATE=$2; LOSSES=${3:-"10 20 30"}; PROFS=${4:-"light"}
L=hw/bridge.log
wait_rate() { for i in $(seq 60); do grep -a 'air #RX ' $L | tail -1 | grep -q "cs=0 rate=$1 " && return 0; sleep 1; done; return 1; }
python3 hw/pin_rate.py $RATE >/dev/null
wait_rate $RATE || { echo "{\"label\":\"$TAG\",\"error\":\"rate $RATE not reached\"}"; exit 1; }
for loss in $LOSSES; do
  python3 hw/set_loss.py $loss >/dev/null
  sleep 2
  ./ota_run.sh "$TAG-r$RATE-l$loss" $PROFS
done
python3 hw/set_loss.py 0 >/dev/null
python3 hw/pin_rate.py -1 >/dev/null
