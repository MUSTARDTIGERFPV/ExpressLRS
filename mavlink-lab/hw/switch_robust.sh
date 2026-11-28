#!/bin/bash
# Rate-switch robustness on flashed boards: pinned switches under injected loss, then link loss mid-switch.
# usage: switch_robust.sh TAG TXCOM RXCOM [N=30] [losses="20 40 60"] [dropN=20]
cd "$(dirname "$0")/.."
TAG=$1; TX=$2; RX=$3; N=${4:-30}; LOSSES=${5:-"20 40 60"}; DN=${6:-20}
powershell -NoProfile -File hw/kill_bridge.ps1 > /dev/null 2>&1
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
sleep 3
echo "{\"label\":\"$TAG\",\"cold_acq_s\":$(python hw/wait_link.py 300)}"
for L in $LOSSES; do
  python hw/set_loss.py $L > /dev/null
  sleep 3
  python hw/switch_stress.py ${TAG}_l$L $N 60
done
python hw/set_loss.py 0 > /dev/null
sleep 5
[ "$DN" -gt 0 ] && python hw/drop_switch.py ${TAG}_drop $DN 6 60 ${DROP_RATES:-10,11,12,13} ${DROP_ORDER:-mix}
cp -f hw/bridge.log hw/bridge_$TAG.log
