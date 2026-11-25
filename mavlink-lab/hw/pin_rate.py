#!/usr/bin/env python3
"""Pin the MLINK air rate from the GCS side (or return to automatic), through the bridge's GCS port.

usage: pin_rate.py RATE_INDEX|-1 [tcp:127.0.0.1:5820]
The TX endpoint consumes COMMAND_LONG(command 31010) addressed to component 68 and does not forward it.
"""
import os, sys, time
os.environ['MAVLINK20'] = '1'  # the TX only intercepts MAVLink 2 frames (pymavlink defaults to v1)
from pymavlink import mavutil

rate = int(sys.argv[1])
url = sys.argv[2] if len(sys.argv) > 2 else "tcp:127.0.0.1:5820"
c = mavutil.mavlink_connection(url, source_system=255, source_component=190)
for _ in range(5):
    c.mav.heartbeat_send(6, 8, 0, 0, 0)
    c.mav.command_long_send(0, 68, 31010, 0, float(rate), 0, 0, 0, 0, 0, 0)
    time.sleep(0.2)
print(f"pin rate {rate} sent")
