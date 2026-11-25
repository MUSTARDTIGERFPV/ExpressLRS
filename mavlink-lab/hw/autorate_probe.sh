#!/bin/bash
# Auto-rate under injected loss (no attenuators): unpinned, step the TX's injected loss and log the rate it settles on.
cd "$(dirname "$0")/.."
: > hw/bridge.log
python hw/bridge.py --air COM50 --sitl 127.0.0.1:5802 --ground COM9 --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
sleep 3
for i in $(seq 40); do python hw/pin_rate.py -1 > /dev/null; grep -aq 'air #RX .*cs=0 ' hw/bridge.log && break; sleep 2; done
for loss in 0 20 40 60 0; do
  python hw/set_loss.py $loss > /dev/null
  echo "# loss $loss at $(date +%s)"
  for i in $(seq 18); do python hw/pin_rate.py -1 > /dev/null; sleep 5; done
done
python hw/set_loss.py 0 > /dev/null
cp -f hw/bridge.log hw/bridge_autorate.log
