#!/usr/bin/env python3
"""Link loss while a rate switch is pending: the case where a stale announcement could make the RX switch alone.

Each round: pin a new rate, wait a random 0-250 ms (inside the announcement window), inject 100 % loss on the TX
for FADE seconds (past the 4 s grace, so both ends go to the rendezvous), clear it, then check that
  1. the RX reconnects within TMO seconds,
  2. the TX and RX end up on the same rate,
  3. the link then stays up for HOLD seconds with no further drop (a stale 'R' would knock it over again).
The pin stays in force, so after the reconnect the TX re-applies it: ending on the target is expected.
Order per round is random: pin then fade (the RX may have heard the announcement), or fade then pin (an
announcement sent into a dead link, which the RX never hears before the loss).
usage: drop_switch.py LABEL N [fade_s=6] [hold_s=60] [rates=10,11,12,13] [order=mix|pin|fade]
"""
import json, os, random, re, sys, time
os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil

LABEL, N = sys.argv[1], int(sys.argv[2])
FADE = float(sys.argv[3]) if len(sys.argv) > 3 else 6
HOLD = float(sys.argv[4]) if len(sys.argv) > 4 else 60
RATES = [int(x) for x in (sys.argv[5] if len(sys.argv) > 5 else "10,11,12,13").split(",")]
ORDER = sys.argv[6] if len(sys.argv) > 6 else "mix"
TMO = 60
LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bridge.log")
c = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)
rx_re = re.compile(rb"air #RX t=\d+ cs=(\d+) rate=(\d+) lq=(\d+)")
tx_re = re.compile(rb"gnd #TX t=\d+ cs=(\d+) rate=(\d+)")


def cmd(cid, p1):
    for _ in range(3):
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        c.mav.command_long_send(0, 68, cid, 0, float(p1), 0, 0, 0, 0, 0, 0)
        time.sleep(0.02)


def tail(pos):
    with open(LOG, "rb") as f:
        f.seek(pos)
        d = f.read()
    return d, pos + len(d)


def last(regex):
    d, _ = tail(max(0, os.path.getsize(LOG) - 4000))
    m = regex.findall(d)
    return (int(m[-1][0]), int(m[-1][1])) if m else (None, None)


def drain():
    # read whatever the bridge sent us: a socket nobody reads fills up, the bridge blocks on it, and its TX-side
    # reader stalls with it (a 30 min run lost the TX's status lines that way)
    while c.recv_msg() is not None:
        pass


def hb_sleep(s):
    end = time.time() + s
    while time.time() < end:
        c.mav.heartbeat_send(6, 8, 0, 0, 0)
        drain()
        time.sleep(min(0.5, max(0.0, end - time.time())))


rng = random.Random(7)
stats = {"pass": 0, "fail": 0}
cmd(31011, 0)
hb_sleep(2)
cur = last(rx_re)[1]
for i in range(N):
    to = rng.choice([r for r in RATES if r != cur])
    delay = rng.uniform(0, 0.25)
    order = rng.choice(["pin", "fade"]) if ORDER == "mix" else ORDER
    if order == "pin":
        cmd(31010, to)
        time.sleep(delay)
        cmd(31011, 100)
    else:
        cmd(31011, 100)
        time.sleep(delay)
        cmd(31010, to)
    hb_sleep(FADE - delay)
    cmd(31011, 0)
    # 1: reconnect = both ends report connected on the same rate for 3 s running. The RX alone is not enough: SYNCs
    # get through the injected loss and its grace period keeps it "connected" on the old rate for a while.
    t0, up_t, run = time.time(), None, 0
    while time.time() - t0 < TMO and up_t is None:
        hb_sleep(1.0)
        rx_cs, rx_rate = last(rx_re)
        tx_cs, tx_rate = last(tx_re)
        run = run + 1 if (rx_cs == 0 and tx_cs == 0 and rx_rate == tx_rate) else 0
        if run >= 3:
            up_t = time.time() - t0 - 2
    # 3: stays up, and 2: both ends agree once settled
    drops, rx_rates = 0, set()
    if up_t is not None:
        hold_pos = os.path.getsize(LOG)
        hb_sleep(HOLD)
        d, _ = tail(hold_pos)
        for cs, rate, lq in rx_re.findall(d):
            rx_rates.add(int(rate))
            if int(cs) != 0:
                drops += 1
    rx_cs, rx_rate = last(rx_re)
    tx_cs, tx_rate = last(tx_re)
    ok = up_t is not None and drops == 0 and rx_cs == 0 and tx_cs == 0 and rx_rate == tx_rate and rx_rate == to
    stats["pass" if ok else "fail"] += 1
    print(json.dumps({"label": LABEL, "i": i, "from": cur, "pin": to, "order": order, "delay_ms": round(delay * 1000),
                      "up_s": round(up_t, 1) if up_t is not None else None, "drops_in_hold": drops,
                      "rx": [rx_cs, rx_rate], "tx": [tx_cs, tx_rate], "rx_rates_in_hold": sorted(rx_rates),
                      "ok": ok}), flush=True)
    cur = rx_rate if rx_rate is not None else cur
cmd(31011, 0)
print(json.dumps({"label": LABEL, "summary": stats}), flush=True)
