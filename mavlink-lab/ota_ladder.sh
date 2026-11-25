#!/bin/bash
# OTA scorecards per MLINK rate: pin each rate through the bridge, run the harness, append to results_ota.jsonl.
# usage: ota_ladder.sh TAG  (bench must be up: SITL + truth_proxy + bridge on 5820)
cd "$(dirname "$0")"
TAG=${1:-ladder}
L=hw/bridge.log
wait_rate() { # wait until the air side reports rate=$1 and cs=0
  for i in $(seq 60); do grep -a 'air #RX ' $L | tail -1 | grep -q "cs=0 rate=$1 " && return 0; sleep 1; done; return 1; }
python3 hw/pin_rate.py 10 >/dev/null; wait_rate 10 || echo "rate 10 not reached"
for spec in "10:mp light" "11:mp light" "12:light" "13:light"; do
  r=${spec%%:*}; profs=${spec#*:}
  python3 hw/pin_rate.py $r >/dev/null
  if ! wait_rate $r; then echo "{\"label\":\"$TAG-r$r\",\"error\":\"rate not reached\"}"; continue; fi
  sleep 3
  ./ota_run.sh "$TAG-r$r" $profs
done
python3 hw/pin_rate.py -1 >/dev/null
