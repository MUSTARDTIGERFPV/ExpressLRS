#!/bin/bash
# Build + flash each coding variant on both boards, then run the co-located burst sweep at M100.
# usage: burst_variants.sh TXCOM RXCOM "label:crcode ..."      e.g. "cr47:0x03 li48:0x07 cr45:0x01 cr48:0x04"
cd "$(dirname "$0")/../.."
TX=$1; RX=$2; VARIANTS=$3
for v in $VARIANTS; do
  label=${v%%:*}; cr=${v#*:}
  echo "=== $label (CR code $cr)"
  bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 -DMLINK_BENCH_BURST -DMLINK_BENCH_PADUP -DMLINK_BENCH_CR=$cr -DMLINK_BENCH_LINKRADIO=2 $EXTRA_TX" || exit 1
  bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_BENCH_CR=$cr" || exit 1
  bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
  (cd mavlink-lab/hw && PYTHONIOENCODING=utf-8 python burst_sweep.py $TX $RX ${label}-chirp 12 100 3 12 | tee -a ../results_burst.jsonl)
done
