#!/usr/bin/env python3
"""Dynamic power vs auto-rate ordering, with the TX's virtual path loss (bench command 31014).

Turns dynamic power on with the power cap at PWR (level index), then ramps the virtual path loss up from LO to HI
and back down in STEP dB steps, DWELL s each. Afterwards it reads the TX's '#TXL' lines and scores every event:
  - a rate step DOWN while power was below the cap = violation (power should have gone up first)
  - a power DECREASE while a faster rung would have had margin at full power = violation (rate should go up first)
It also reports how long the link sat on each rung and at each power per path-loss step.
usage: pwr_order.py LABEL [pwr=3] [lo=80] [hi=116] [step=3] [dwell=25] [dnoff=0]
  dnoff: dB the downlink loses less than the uplink (an RX on more power than the TX; 0 = as wired)
"""
import collections, json, os, re, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

LABEL = sys.argv[1]
PWR = int(sys.argv[2]) if len(sys.argv) > 2 else 3
LO = float(sys.argv[3]) if len(sys.argv) > 3 else 80
HI = float(sys.argv[4]) if len(sys.argv) > 4 else 116
STEP = float(sys.argv[5]) if len(sys.argv) > 5 else 3
DWELL = float(sys.argv[6]) if len(sys.argv) > 6 else 25
DNOFF = float(sys.argv[7]) if len(sys.argv) > 7 else 0
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bridge.log")
SENS = {10: -107, 11: -112, 12: -114, 13: -117}
ORDER = [10, 11, 12, 13]  # fast -> robust
UP_DB = 4
c = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)


def cmd(path, dyn=-1, pwr=-1):
    # param4 = downlink offset, re-sent every time (the TX takes it with each path command)
    for _ in range(3):
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        c.mav.command_long_send(0, 68, 31014, 0, float(path), float(dyn), float(pwr), float(DNOFF), 0, 0, 0)
        time.sleep(0.05)


def hb_sleep(s):
    end = time.time() + s
    while time.time() < end:
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        while c.recv_msg() is not None:
            pass
        time.sleep(0.5)


steps = []
v = LO
while v <= HI + 1e-9:
    steps.append(v)
    v += STEP
steps = steps + steps[-2::-1]
start = os.path.getsize(LOG)
cmd(LO, 1, PWR)
hb_sleep(10)
marks = []
for p in steps:
    cmd(p)
    marks.append((time.time(), p))
    hb_sleep(DWELL)
cmd(0, 0, PWR)

# ---- analysis ----
txl = re.compile(rb"(\d+\.\d+) gnd #TXL .*?rssi=(-?\d+) m=(-?\d+) .*?pwr=(\d+)/(\d+)/(\d+) dyn=(\d+) hold=(\d+) path=(-?\d+) full=(-?\d+)")
txr = re.compile(rb"(\d+\.\d+) gnd #TX t=\d+ cs=(\d+) rate=(\d+)")
with open(LOG, "rb") as f:
    f.seek(start)
    d = f.read()
rows, rate = [], None
for line in d.split(b"\n"):
    m = txr.match(line)
    if m:
        rate = (int(m[2]), int(m[3]))
        continue
    m = txl.match(line)
    if m and rate:
        rows.append(dict(t=float(m[1]), rssi=int(m[2]), pwr=int(m[4]), cap=int(m[5]), hold=int(m[8]),
                         path=int(m[9]), full=int(m[10]), cs=rate[0], rate=rate[1]))
DBM = [10, 14, 17, 20, 24, 27, 30, 33]
viol_down, viol_pwr, downs, pdecs = 0, 0, 0, 0
for a, b in zip(rows, rows[1:]):
    if a["cs"] != 0 or b["cs"] != 0:
        continue
    if ORDER.index(b["rate"]) > ORDER.index(a["rate"]):
        downs += 1
        if a["pwr"] < a["cap"]:
            viol_down += 1
    if b["pwr"] < a["pwr"]:
        pdecs += 1
        # was a faster rung reachable at full power just before the decrease? (the firmware's own full-power estimate:
        # only the uplink gains, so a downlink-limited link has nothing to gain)
        full = a["full"]
        faster = [r for r in ORDER[:ORDER.index(a["rate"])] if full - SENS[r] >= UP_DB + 2]
        if faster:
            viol_pwr += 1
per = []
for i, (t0, p) in enumerate(marks):
    t1 = marks[i + 1][0] if i + 1 < len(marks) else 1e12
    seg = [r for r in rows if t0 + DWELL / 2 <= r["t"] < t1]  # second half of the dwell: settled
    if seg:
        rc = collections.Counter(r["rate"] for r in seg)
        pc = collections.Counter(r["pwr"] for r in seg)
        lost = sum(1 for r in seg if r["cs"] != 0)
        per.append({"path": p, "rate": rc.most_common(1)[0][0], "pwr": pc.most_common(1)[0][0], "lost": lost})
print(json.dumps({"label": LABEL, "steps": per}))
print(json.dumps({"label": LABEL, "rate_downs": downs, "rate_changes": sum(1 for a, b in zip(rows, rows[1:]) if a["rate"] != b["rate"]), "downs_with_headroom": viol_down,
                  "power_decreases": pdecs, "decreases_with_faster_rung_reachable": viol_pwr}))
