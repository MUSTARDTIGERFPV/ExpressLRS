#!/bin/bash
# equal-sensitivity class (900 MHz SF6 BW500, about -112 dBm): MLINK 30 ms frames, stock 100Hz Full, mLRS 19 Hz;
# plus the faster neighbours stock 200Hz Full (LR1121, -111) and mLRS 31 Hz (SF5, -111)
cd "$(dirname "$0")"
for prof in light mp; do
  H="--loss 0 0.2 --tel-secs 20 --profile $prof"
  bash run_emu.sh mlink-sf6 "--frame-us 30000" "$H"
  bash run_emu.sh mlrs-19 "--model mlrs --rate 19" "$H"
  bash run_emu.sh stock-100full "--model stock --rate 100 --ota 8 --handset 1" "$H"
  bash run_emu.sh stock-200full "--model stock --rate 200 --ota 8 --handset 1" "$H"
  bash run_emu.sh mlrs-31 "--model mlrs --rate 31" "$H"
done
