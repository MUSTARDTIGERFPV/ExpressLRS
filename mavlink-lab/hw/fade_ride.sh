#!/bin/bash
# usage: fade_ride.sh TAG TXCOM RXCOM [N=10] [fade_s=2.5] [rates="13 10"]
cd "$(dirname "$0")/.."
TAG=$1; TX=$2; RX=$3; N=${4:-10}; FADE=${5:-2.5}; RATES=${6:-"13 10"}
powershell -NoProfile -File hw/kill_bridge.ps1 > /dev/null 2>&1
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
sleep 3
python hw/wait_link.py 300 > /dev/null
for R in $RATES; do python hw/fade_ride.py ${TAG}_r$R $R $N $FADE; done
cp -f hw/bridge.log hw/bridge_$TAG.log
