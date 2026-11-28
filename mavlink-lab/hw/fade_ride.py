#!/usr/bin/env python3
"""Short fades on a pinned rate: does the link ride through the grace period?

Each round injects 100 % loss for FADE seconds (shorter than the 4 s grace), clears it, and watches both ends'
status lines. 'ride' = the RX never left connected and the TX is connected again within 2 s of the fade's end;
'rejoin' = it came back through a rendezvous; 'fail' = no link within 60 s.
usage: fade_ride.py LABEL RATE N [fade_s=2.5]
"""
import json, os, re, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

LABEL, RATE, N = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
FADE = float(sys.argv[4]) if len(sys.argv) > 4 else 2.5
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bridge.log")
c = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)
rx_re = re.compile(rb"air #RX t=\d+ cs=(\d+) rate=(\d+)")
tx_re = re.compile(rb"gnd #TX t=\d+ cs=(\d+) rate=(\d+)")


def cmd(cid, p1):
    for _ in range(3):
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        c.mav.command_long_send(0, 68, cid, 0, float(p1), 0, 0, 0, 0, 0, 0)
        time.sleep(0.02)


def hb_sleep(s):
    end = time.time() + s
    while time.time() < end:
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        while c.recv_msg() is not None:
            pass
        time.sleep(min(0.25, max(0.0, end - time.time())))


def last(regex):
    with open(LOG, "rb") as f:
        f.seek(max(0, os.path.getsize(LOG) - 4000))
        m = regex.findall(f.read())
    return (int(m[-1][0]), int(m[-1][1])) if m else (None, None)


cmd(31011, 0)
cmd(31010, RATE)
t0 = time.time()
while time.time() - t0 < 60 and last(rx_re) != (0, RATE):
    hb_sleep(1)
hb_sleep(5)
stats = {"ride": 0, "rejoin": 0, "fail": 0}
for i in range(N):
    pos = os.path.getsize(LOG)
    cmd(31011, 100)
    hb_sleep(FADE)
    cmd(31011, 0)
    t_end = time.time()
    tx_back = None
    while time.time() - t_end < 60:
        hb_sleep(0.5)
        if last(tx_re)[0] == 0 and last(rx_re)[0] == 0:
            tx_back = time.time() - t_end
            break
    hb_sleep(4)
    with open(LOG, "rb") as f:
        f.seek(pos)
        d = f.read()
    rx_left = any(int(cs) != 0 for cs, r in rx_re.findall(d))
    tx_left = any(int(cs) != 0 for cs, r in tx_re.findall(d))
    kind = "fail" if tx_back is None else "ride" if (not rx_left and tx_back < 2) else "rejoin"
    stats[kind] += 1
    print(json.dumps({"label": LABEL, "i": i, "rate": RATE, "fade_s": FADE, "kind": kind, "back_s": None if tx_back is None else round(tx_back, 1),
                      "rx_left": rx_left, "tx_left": tx_left}), flush=True)
    hb_sleep(6)
cmd(31010, -1)
print(json.dumps({"label": LABEL, "rate": RATE, "summary": stats}), flush=True)
