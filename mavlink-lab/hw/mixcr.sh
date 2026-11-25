#!/bin/bash
# Does an SX1280 configured for one CR decode explicit-header packets sent with another (incl. LI)?
# usage: mixcr.sh TAG TXCOM RXCOM TXCR RXCR   e.g. mixcr.sh a COM9 COM50 0x02 0x07
cd "$(dirname "$0")/../.."
TAG=$1; TX=$2; RX=$3
bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 -DMLINK_BENCH_CR=$4" || exit 1
bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_BENCH_CR=$5" || exit 1
bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
cd mavlink-lab
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
sleep 3
for i in $(seq 45); do python hw/pin_rate.py -1 > /dev/null; sleep 3; done
cp -f hw/bridge.log hw/bridge_mix$TAG.log
echo "== $TAG TX $4 RX $5"
grep -a "air #RX \|air #RXD" hw/bridge.log | awk '/air #RX /{r=$5" "$6" "$7} /air #RXD/{print r, $4, $6, $7}' | uniq -c | tail -6
grep -a "gnd #TX \|gnd #TXM" hw/bridge.log | awk '/gnd #TX /{t=$5" "$6" "$7} /gnd #TXM/{print t, $20}' | uniq -c | tail -4
