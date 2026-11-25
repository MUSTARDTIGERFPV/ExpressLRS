#!/usr/bin/env python3
"""Bench loss injection on the MLINK TX (both directions): set_loss.py PERCENT [tcp:127.0.0.1:5820]"""
import os, sys, time
os.environ['MAVLINK20'] = '1'  # the TX only intercepts MAVLink 2 frames (pymavlink defaults to v1)
from pymavlink import mavutil
pct = float(sys.argv[1])
c = mavutil.mavlink_connection(sys.argv[2] if len(sys.argv) > 2 else "tcp:127.0.0.1:5820", source_system=255, source_component=190)
for _ in range(5):
    c.mav.heartbeat_send(6, 8, 0, 0, 0)
    c.mav.command_long_send(0, 68, 31011, 0, pct, 0, 0, 0, 0, 0, 0)
    time.sleep(0.2)
print(f"loss {pct}% sent")
