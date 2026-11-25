#!/bin/bash
# Build + flash (non-bench MLINK), bridge up, then the seamless-switch stress.
# usage: night_switch.sh TAG TXCOM RXCOM N [noflash]
cd "$(dirname "$0")/../.."
TAG=$1; TX=$2; RX=$3; N=${4:-40}
if [ "$5" != noflash ]; then
  bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 $EXTRA" || exit 1
  bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK -DMLINK_FEI $EXTRA" || exit 1
  bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
fi
cd mavlink-lab
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
T0=$(date +%s)
for i in $(seq 300); do grep -aq 'air #RX .*cs=0 ' hw/bridge.log && break; sleep 1; done
echo "{\"label\":\"$TAG\",\"cold_acq_s\":$(( $(date +%s) - T0 ))}"
python hw/switch_stress.py $TAG $N 40
cp -f hw/bridge.log hw/bridge_$TAG.log
