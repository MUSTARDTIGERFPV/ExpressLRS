#!/bin/bash
# FTP bulk download per multi-radio mode and rate. usage: ftp_ladder.sh TAG TXCOM RXCOM ["0 1 2"] ["10 11"] [REPS]
cd "$(dirname "$0")/.."
TAG=$1; TX=$2; RX=$3; MODES=${4:-"0 1 2"}; RATES=${5:-"10 11"}; REPS=${6:-2}
L=hw/bridge.log
: > $L
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log $L > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
python hw/pin_rate.py -1 > /dev/null; for i in $(seq 120); do grep -a 'air #RX ' $L | tail -1 | grep -q 'cs=0 ' && break; sleep 1; done
echo "# link up after ${i}s"
wait_rate() { for i in $(seq 60); do grep -a 'air #RX ' $L | tail -1 | grep -q "cs=0 rate=$1 " && return 0; sleep 1; done; return 1; }
for m in $MODES; do
  python hw/set_mr.py $m > /dev/null; sleep 4
  for r in $RATES; do
    python hw/pin_rate.py $r > /dev/null
    wait_rate $r || { echo "{\"label\":\"$TAG-m$m-r$r\",\"error\":\"rate not reached\"}"; continue; }
    sleep 3
    for k in $(seq $REPS); do
      python hw/ftp_bulk.py $FTPARGS --ref hw/ftp256k.bin --label "$TAG-m$m-r$r" | tee -a results_ftp.jsonl
      echo "   $(grep -a 'gnd #MR' $L | tail -1 | cut -c15-) | $(grep -a 'gnd #TX ' $L | tail -1 | cut -c15-100)"
    done
  done
done
cp -f $L hw/bridge_$TAG.log
