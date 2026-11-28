#!/bin/bash
# Auto-rate under stepped injected loss, unpinned. Logs '# loss L at T' markers; analyze with autorate_steps.py.
# usage: autorate_steps.sh TAG TXCOM RXCOM [step_s=90] [losses="0 20 40 60 70 80 60 40 20 0"]
cd "$(dirname "$0")/.."
TAG=$1; TX=$2; RX=$3; STEP=${4:-90}; LOSSES=${5:-"0 20 40 60 70 80 60 40 20 0"}
powershell -NoProfile -File hw/kill_bridge.ps1 > /dev/null 2>&1
: > hw/bridge.log
python hw/bridge.py --air $RX --sitl 127.0.0.1:5802 --ground $TX --listen 5820 --log hw/bridge.log > /dev/null 2>&1 &
BR=$!
trap "kill $BR 2>/dev/null" EXIT
sleep 3
python hw/wait_link.py 300 > /dev/null
: > hw/${TAG}_marks.txt
for L in $LOSSES; do
  python hw/set_loss.py $L > /dev/null
  echo "$L $(date +%s.%N)" >> hw/${TAG}_marks.txt
  python hw/wait_link.py 1 > /dev/null 2>&1  # one heartbeat; the bridge keeps GCS traffic flowing
  python - "$STEP" <<'EOF'
import os, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil
c = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)
end = time.time() + float(sys.argv[1])
while time.time() < end:
    c.mav.heartbeat_send(6, 8, 0, 0, 0)
    while c.recv_msg() is not None:
        pass
    time.sleep(1)
EOF
done
python hw/set_loss.py 0 > /dev/null
cp -f hw/bridge.log hw/bridge_$TAG.log
