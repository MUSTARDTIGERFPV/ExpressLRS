#!/bin/bash
# Overnight: build + flash the non-bench MLINK firmware, bring up the bridge, run the ladder scorecards and loss runs.
# usage: night_ladder.sh TAG TXCOM RXCOM     (SITL + truth_proxy must already be up in WSL)
cd "$(dirname "$0")/../.."
TAG=$1; TX=$2; RX=$3
set -o pipefail
bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 $EXTRA" || exit 1
bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK -DMLINK_FEI $EXTRA" || exit 1
bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
cd mavlink-lab
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
python hw/pin_rate.py -1 > /dev/null; for i in $(seq 120); do grep -aq 'air #RX .*cs=0 ' hw/bridge.log && break; sleep 1; done
echo "# link up after ${i}s"
./ota_ladder.sh $TAG
./ota_loss.sh ${TAG}loss 10 "10 20 30" light
./ota_loss.sh ${TAG}loss 11 "10 20 30" light
./ota_loss.sh ${TAG}loss 12 "10 20" light
