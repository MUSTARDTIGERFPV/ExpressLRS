#!/bin/bash
# Per-packet CR vs a co-located burst source: build + flash each policy variant (LI configured on both ends), then
# sweep the burst duty at a fixed burst length.
# usage: pcr_burst_variants.sh TXCOM RXCOM "pcr0 pcr1 pcr2 pcr2t150 ..." [rate] [burst_sym] [up|dl] [pcts]
#   variant pcrN[tT]: MLINK_PCR=N, optional MLINK_PCR_LI_PM=T
#   up: bursts on uplinks, link radio turned down so the burst always wins; dl: bursts in the downlink slot at the TX
cd "$(dirname "$0")/../.."
TX=$1; RX=$2; VARIANTS=$3; RATE=${4:-12}; BSYM=${5:-3}; DIR=${6:-up}; PCTS=${7:-0,10,25,50,100}
if [ "$DIR" = dl ]; then TXB="-DMLINK_BENCH_BURST_DL"; RXB="-DMLINK_BENCH_PADDN"; else TXB="-DMLINK_BENCH_PADUP -DMLINK_BENCH_LINK_RAW=4"; RXB=""; fi
for v in $VARIANTS; do
  p=${v#pcr}; t=""
  case $p in *t*) t="-DMLINK_PCR_LI_PM=${p#*t}";; esac; p=${p:0:1} # pcrNxxx: N = policy, rest is a label
  echo "=== $v (MLINK_PCR=$p $t, $DIR)"
  bash mavlink-lab/hw/build.sh tx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_FORCE_RATE=10 -DMLINK_REL_TX_BUF_LO=4096 -DMLINK_BENCH_BURST -DMLINK_BENCH_CR=0x07 -DMLINK_BENCH_LINKRADIO=2 $TXB -DMLINK_PCR=$p $t $EXTRA_TX" || exit 1
  bash mavlink-lab/hw/build.sh rx "-DBENCH_STATS -DMLINK -DMLINK_FEI -DMLINK_BENCH_CR=0x07 $RXB -DMLINK_PCR=$p $t" || exit 1
  bash mavlink-lab/hw/flash.sh tx $TX && bash mavlink-lab/hw/flash.sh rx $RX || exit 1
  (cd mavlink-lab/hw && PYTHONIOENCODING=utf-8 python pcr_burst.py $TX $RX ${v}-${DIR}-b${BSYM} $RATE $BSYM 4 20 $DIR $PCTS | tee -a ../results_pcr.jsonl)
done
