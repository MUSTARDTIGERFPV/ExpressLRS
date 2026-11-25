#!/bin/bash
# Per-packet CR vs a co-located burst source: build + flash each MLINK_PCR policy (LI configured on both ends, link
# turned down so the burst always wins), then sweep the burst duty at a fixed burst length.
# usage: pcr_burst_variants.sh TXCOM RXCOM "pcr0 pcr1 pcr2" [rate] [burst_sym]
cd "$(dirname "$0")/../.."
TX=$1; RX=$2; VARIANTS=$3; RATE=${4:-12}; BSYM=${5:-3}
for v in $VARIANTS; do
  p=${v#pcr}
  echo "=== $v (MLINK_PCR=$p)"
  bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 -DMLINK_BENCH_BURST -DMLINK_BENCH_PADUP -DMLINK_BENCH_CR=0x07 -DMLINK_BENCH_LINKRADIO=2 -DMLINK_BENCH_LINK_RAW=4 -DMLINK_PCR=$p $EXTRA_TX" || exit 1
  bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_BENCH_CR=0x07 -DMLINK_PCR=$p" || exit 1
  bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
  (cd mavlink-lab/hw && PYTHONIOENCODING=utf-8 python pcr_burst.py $TX $RX ${v}-b${BSYM} $RATE $BSYM 4 20 | tee -a ../results_pcr.jsonl)
done
