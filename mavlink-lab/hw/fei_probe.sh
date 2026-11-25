#!/bin/bash
# RX frequency correction vs link health per rate: pin each rate, run a light scorecard, keep the bridge log.
# usage: fei_probe.sh TAG TXCOM RXCOM "rates"
cd "$(dirname "$0")/../.."
TAG=$1; TX=$2; RX=$3; RATES=${4:-"12 13"}
bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK $FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 $EXTRA" || exit 1
bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK $FEI $EXTRA" || exit 1
bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
cd mavlink-lab
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
sleep 3
for i in $(seq 120); do python hw/pin_rate.py -1 > /dev/null; grep -aq 'air #RX .*cs=0 ' hw/bridge.log && break; sleep 2; done
for r in $RATES; do
  python hw/pin_rate.py $r > /dev/null
  for i in $(seq 60); do grep -a 'air #RX ' hw/bridge.log | tail -1 | grep -q "cs=0 rate=$r " && break; sleep 1; done
  echo "# rate $r at $(date +%s)"
  ./ota_run.sh "$TAG-r$r" light
done
cp -f hw/bridge.log hw/bridge_$TAG.log
