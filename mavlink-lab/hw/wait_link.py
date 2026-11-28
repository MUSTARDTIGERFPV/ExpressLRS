#!/usr/bin/env python3
"""Send GCS heartbeats to the bridge's ground port until the RX reports a link, then print the seconds it took.

The bench TX doesn't transmit until it hears GCS traffic on its UART (cs=5, noCrossfire), so waiting for a link
without sending anything waits forever.
usage: wait_link.py [timeout_s]   exits 1 on timeout
"""
import os, re, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

TMO = float(sys.argv[1]) if len(sys.argv) > 1 else 300
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bridge.log")
rx_re = re.compile(rb"air #RX t=\d+ cs=(\d+) rate=(\d+)")
c = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)
t0 = time.time()
while time.time() - t0 < TMO:
    c.mav.heartbeat_send(6, 8, 0, 0, 0)
    try:
        with open(LOG, "rb") as f:
            f.seek(max(0, os.path.getsize(LOG) - 3000))
            m = rx_re.findall(f.read())
    except OSError:
        m = []
    if m and m[-1][0] == b"0":
        print(round(time.time() - t0, 1))
        sys.exit(0)
    time.sleep(1)
print(-1)
sys.exit(1)
