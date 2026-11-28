#!/bin/bash
# A/B dynamic power vs auto-rate ordering: ordering off (MLINK_BENCH_NO_PWR_ORDER), then on, two sweeps each.
# usage: pwr_order_ab.sh TXCOM RXCOM [tag=po]
cd "$(dirname "$0")/../.."
TX=$1; RX=$2; TAG=${3:-po}
F="-DBENCH_STATS -DMLINK -DMLINK_FEI"
for V in ${VARIANTS:-off on}; do
  X=""; [ $V = off ] && X="-DMLINK_BENCH_NO_PWR_ORDER"
  powershell -NoProfile -File mavlink-lab/hw/kill_bridge.ps1 > /dev/null 2>&1
  bash mavlink-lab/hw/build.sh tx "$F $X" > /dev/null || exit 1
  bash mavlink-lab/hw/flash.sh tx $TX 2> /dev/null || exit 1
  cd mavlink-lab
  : > hw/bridge.log
  python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
  BR=$!
  sleep 3
  python hw/wait_link.py 300 > /dev/null
  for D in 0 20; do python hw/pwr_order.py ${TAG}_${V}_dn$D 3 86 116 3 25 $D; done
  kill $BR 2>/dev/null
  cp -f hw/bridge.log hw/bridge_${TAG}_$V.log
  cd ..
done
