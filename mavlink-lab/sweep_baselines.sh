#!/bin/bash
# waits for the running mlink sweep, then runs stock + mLRS models through the same scorecard
cd "$(dirname "$0")"
while pgrep -f "run_emu.sh mlink" >/dev/null; do sleep 5; done
H="--loss 0 0.1 0.3 --tel-secs 20"
bash run_emu.sh stock-333full "--model stock --rate 333 --ota 8 --handset 1" "$H"
bash run_emu.sh stock-150 "--model stock --rate 150 --ota 4 --handset 1" "$H"
bash run_emu.sh mlrs-31 "--model mlrs --rate 31" "$H"
bash run_emu.sh mlrs-19 "--model mlrs --rate 19" "$H"
