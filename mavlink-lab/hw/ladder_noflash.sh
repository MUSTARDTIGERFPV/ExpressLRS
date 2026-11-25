#!/bin/bash
# Bridge up on the flashed boards, then the ladder scorecards. usage: ladder_noflash.sh TAG TXCOM RXCOM
cd "$(dirname "$0")/.."
TAG=$1; TX=$2; RX=$3
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
python hw/pin_rate.py -1 > /dev/null; for i in $(seq 120); do grep -aq 'air #RX .*cs=0 ' hw/bridge.log && break; sleep 1; done
echo "# link up after ${i}s"
./ota_ladder.sh $TAG
grep -a '#TXP' hw/bridge.log | tail -1; grep -a '#RXP' hw/bridge.log | tail -1
cp -f hw/bridge.log hw/bridge_$TAG.log
