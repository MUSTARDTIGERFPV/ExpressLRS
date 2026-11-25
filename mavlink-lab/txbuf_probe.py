#!/usr/bin/env python3
"""Does ArduPilot (SITL) slow its STREAMS when RADIO_STATUS.txbuf is low? Uses SERIAL2 (tcp 5803)."""
import time
from pymavlink import mavutil


def run(txbuf, secs=12):
    c = mavutil.mavlink_connection("tcp:127.0.0.1:5803", source_system=255, source_component=190)
    r = mavutil.mavlink.MAVLink(None, srcSystem=255, srcComponent=68)
    c.mav.heartbeat_send(6, 8, 0, 0, 0)
    for sid, hz in {1: 10, 2: 5, 3: 5, 6: 10, 10: 20, 11: 20, 12: 5}.items():
        c.mav.request_data_stream_send(1, 1, sid, hz, 1)
    t0 = time.time(); last = 0; n = 0; b = 0; per = []
    while time.time() - t0 < secs:
        if time.time() - last > 0.1:
            c.write(r.radio_status_encode(0, 0, 200, 200, txbuf, 0, 0).pack(r))
            last = time.time()
        m = c.recv_match(blocking=True, timeout=0.05)
        if m and m.get_type() != "BAD_DATA":
            n += 1; b += len(m.get_msgbuf())
        sec = int(time.time() - t0)
        while len(per) <= sec: per.append(0)
        if m: per[sec] += len(m.get_msgbuf())
    c.close(); time.sleep(1.5)
    print(f"txbuf {txbuf:3d}: {n/secs:6.1f} msg/s, {b/secs:7.0f} B/s, per-second B: {per[:secs]}")


for tb in (100, 0, 30, 50, 100):
    run(tb)
