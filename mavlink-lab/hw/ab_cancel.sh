#!/bin/bash
# A/B the stale-switch cancel: same long-announcement bench build with and without MLINK_BENCH_NO_CANCEL.
# usage: ab_cancel.sh TXCOM RXCOM [rounds=20]
cd "$(dirname "$0")/../.."
TX=$1; RX=$2; N=${3:-20}
F="-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_AR_ANNOUNCE_MIN_MS=3000 -DMLINK_AR_ANNOUNCE_MAX_MS=4000"
for V in ${VARIANTS:-new old}; do
  X=""; [ $V = old ] && X="-DMLINK_BENCH_NO_CANCEL"
  powershell -NoProfile -File mavlink-lab/hw/kill_bridge.ps1 > /dev/null 2>&1
  bash mavlink-lab/hw/build.sh tx "$F -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 $X" > /dev/null || exit 1
  bash mavlink-lab/hw/build.sh rx "$F $X" > /dev/null || exit 1
  bash mavlink-lab/hw/flash.sh tx $TX 2> /dev/null && bash mavlink-lab/hw/flash.sh rx $RX 2> /dev/null || exit 1
  bash mavlink-lab/hw/switch_robust.sh ${ABTAG:-ab2}$V $TX $RX 1 "0" $N > mavlink-lab/hw/${ABTAG:-ab2}$V.jsonl 2>&1
  grep -a summary mavlink-lab/hw/${ABTAG:-ab2}$V.jsonl | tail -1
done
