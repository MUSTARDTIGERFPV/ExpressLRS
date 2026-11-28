#!/usr/bin/env python3
"""Seamless rate-switch stress: pin a sequence of MLINK rates through the bridge's GCS port and score every switch.

For each step: pin the target, then watch the RX's 1 Hz '#RX' lines in the bridge log until it reports cs=0 at the
target rate. A switch is 'seamless' if the RX never left connected (cs=0) on the way, 'recovered' if it dropped and
came back at the target, 'failed' if not at the target within the timeout. One JSON line per switch.
usage: switch_stress.py LABEL N [timeout_s] [rates]    rates default "10,11,12,13"
"""
import json, os, random, re, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

LABEL, N = sys.argv[1], int(sys.argv[2])
TMO = float(sys.argv[3]) if len(sys.argv) > 3 else 30
RATES = [int(x) for x in (sys.argv[4] if len(sys.argv) > 4 else "10,11,12,13").split(",")]
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bridge.log")
c = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)
rx_re = re.compile(rb"air #RX t=\d+ cs=(\d+) rate=(\d+) lq=(\d+)")


def tail_from(pos):
    with open(LOG, "rb") as f:
        f.seek(pos)
        d = f.read()
    return d, pos + len(d)


def pin(r):
    for _ in range(3):
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        c.mav.command_long_send(0, 68, 31010, 0, float(r), 0, 0, 0, 0, 0, 0)
        time.sleep(0.05)


def state():
    d, _ = tail_from(max(0, os.path.getsize(LOG) - 4000))
    m = rx_re.findall(d)
    return (int(m[-1][0]), int(m[-1][1])) if m else (None, None)


cur = state()[1]
rng = random.Random(1)
stats = {"seamless": 0, "recovered": 0, "failed": 0}
for i in range(N):
    to = rng.choice([r for r in RATES if r != cur])
    pos = os.path.getsize(LOG)
    t0 = time.time()
    pin(to)
    lost, reached, t_reach, lq_min = False, False, None, 100
    while time.time() - t0 < TMO:
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        while c.recv_msg() is not None:  # keep the bridge's socket drained
            pass
        time.sleep(0.5)
        d, pos = tail_from(pos)
        for cs, rate, lq in rx_re.findall(d):
            cs, rate, lq = int(cs), int(rate), int(lq)
            if cs != 0:
                lost = True
            elif rate == to:
                reached, t_reach = True, time.time() - t0
            lq_min = min(lq_min, lq)
        if reached:
            break
    kind = "failed" if not reached else "recovered" if lost else "seamless"
    stats[kind] += 1
    print(json.dumps({"label": LABEL, "i": i, "from": cur, "to": to, "kind": kind,
                      "t": round(t_reach, 1) if t_reach else None, "lq_min": lq_min}), flush=True)
    if not reached:
        cur = state()[1]
    else:
        cur = to
        time.sleep(3)  # let the new rate settle before the next switch
print(json.dumps({"label": LABEL, "summary": stats}), flush=True)
