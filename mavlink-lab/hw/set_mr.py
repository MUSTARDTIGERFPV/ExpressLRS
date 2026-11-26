#!/usr/bin/env python3
"""Set the MLINK multi-radio mode from the GCS side (through the bridge's GCS port).
usage: set_mr.py 0|1|2 [tcp:127.0.0.1:5820]     0 off, 1 redundancy, 2 speed  (COMMAND_LONG 31013 to component 68)"""
import os, sys, time
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil
mode = int(sys.argv[1])
c = mavutil.mavlink_connection(sys.argv[2] if len(sys.argv) > 2 else "tcp:127.0.0.1:5820", source_system=255, source_component=190)
for _ in range(5):
    c.mav.heartbeat_send(6, 8, 0, 0, 0)
    c.mav.command_long_send(0, 68, 31013, 0, float(mode), 0, 0, 0, 0, 0, 0)
    time.sleep(0.2)
print(f"multi-radio mode {mode} sent")
