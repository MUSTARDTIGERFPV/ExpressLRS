#!/usr/bin/env python3
"""Co-located burst sweep: how much of a burst on the link's channel does each LoRa coding option survive?

Drives the TX directly over its serial (GCS side): keeps it awake with heartbeats, pins an MLINK rate (31010), then
for each burst length sets the TX's co-located burst source (31012: us, % of uplinks) and measures the RX's uplink
decode rate from its bench lines (#RX lq, #RXD mlinkOk/crcFail) and the TX's (#TXL frames, #TXB bursts).
Needs the BENCH build: TX -DMLINK_BENCH_BURST -DMLINK_BENCH_PADUP -DMLINK_BENCH_CR=..., RX the same CR.

usage: burst_sweep.py TXPORT RXPORT LABEL [rate] [pct] [settle_s] [measure_s]
"""
import json, os, re, sys, threading, time
os.environ["MAVLINK20"] = "1"
import serial
from pymavlink.dialects.v20 import ardupilotmega as mav

TXP, RXP, LABEL = sys.argv[1], sys.argv[2], sys.argv[3]
RATE = int(sys.argv[4]) if len(sys.argv) > 4 else 12
PCT = int(sys.argv[5]) if len(sys.argv) > 5 else 100
SETTLE = float(sys.argv[6]) if len(sys.argv) > 6 else 3
MEAS = float(sys.argv[7]) if len(sys.argv) > 7 else 12
RATES = {10: (5, 812500), 11: (6, 406250), 12: (7, 406250), 13: (8, 406250)}
sf, bw = RATES[RATE]
TS = (1 << sf) * 1e6 / bw
SYMS = [0, 1, 2, 3, 4, 6, 8, 12, 16, 24]

g = mav.MAVLink(None, srcSystem=255, srcComponent=190)
ports = {}
for n, p in (("tx", TXP), ("rx", RXP)):
    s = serial.Serial(); s.port = p; s.baudrate = 460800; s.timeout = 0.05; s.write_timeout = 1; s.dtr = False; s.rts = False; s.open()
    ports[n] = s
lines = {"tx": [], "rx": []}
lock = threading.Lock()
stop = False


def reader(n):
    buf = b""
    while not stop:
        buf += ports[n].read(4096)
        for m in re.finditer(rb"#[A-Z]{2,4} [ -~]{0,400}\n", buf):
            with lock:
                lines[n].append((time.time(), m.group(0).decode()))
        buf = buf[-500:]


for n in ports:
    threading.Thread(target=reader, args=(n,), daemon=True).start()


def send(msg):
    try:
        ports["tx"].write(msg.pack(g))
    except serial.SerialTimeoutException:
        pass  # transient (e.g. while the board reboots); the next heartbeat/command retries


def cmd(c, p1, p2=0):
    for _ in range(3):
        send(g.command_long_encode(0, 68, c, 0, float(p1), float(p2), 0, 0, 0, 0, 0))
        time.sleep(0.05)


def keepalive():
    while not stop:
        send(g.heartbeat_encode(6, 8, 0, 0, 0))
        time.sleep(0.5)


threading.Thread(target=keepalive, daemon=True).start()


def last(n, tag, since):
    with lock:
        for t, l in reversed(lines[n]):
            if t >= since and l.startswith(tag):
                return l
    return None


def kv(l):
    return {k: v for k, v in re.findall(r"(\w+)=(-?\d+)", l or "")}


# get a link first (automatic rate: rendezvous at M20; cold acquisition directly at a slow rate is unreliable),
# then pin the test rate, which switches seamlessly
cmd(31012, 0, 0)


def wait_rx(pred, secs):
    t0 = time.time()
    while time.time() - t0 < secs:
        l = last("rx", "#RX t=", time.time() - 2)
        if l and pred(l):
            return True
        time.sleep(1)
    return False


switch_tries = 0
for attempt in range(5):
    cmd(31010, -1)  # automatic: after a loss the TX rendezvous at M20
    if not wait_rx(lambda l: " cs=0 " in l, 180):
        continue
    cmd(31010, RATE)
    switch_tries += 1
    if wait_rx(lambda l: f" cs=0 rate={RATE} " in l, 20):
        break
else:
    print(json.dumps({"label": LABEL, "error": "no link at rate", "switch_tries": switch_tries}))
    sys.exit(1)
print(f"# reached rate {RATE} after {switch_tries} switch attempt(s)", flush=True)

print(f"# {LABEL}: rate {RATE} (SF{sf}, {bw / 1000:.0f} kHz), symbol {TS:.0f} us, bursts on {PCT}% of uplinks", flush=True)
for nsym in SYMS:
    us = int(nsym * TS)
    cmd(31012, us, PCT if us else 0)
    time.sleep(SETTLE)
    ta = time.time()
    a_rx, a_tx, a_b = kv(last("rx", "#RXD", ta - 1.5)), kv(last("tx", "#TXL", ta - 1.5)), kv(last("tx", "#TXB", ta - 1.5))
    lq = []
    while time.time() - ta < MEAS:
        time.sleep(1)
        l = last("rx", "#RX t=", time.time() - 1.2)
        if l:
            lq.append(int(kv(l).get("lq", 0)))
    b_rx, b_tx, b_b = kv(last("rx", "#RXD", time.time() - 1.5)), kv(last("tx", "#TXL", time.time() - 1.5)), kv(last("tx", "#TXB", time.time() - 1.5))
    d = lambda b, a, k: int(b.get(k, 0)) - int(a.get(k, 0))
    frames = d(b_tx, a_tx, "frames")
    ok = d(b_rx, a_rx, "mlinkOk")
    r = {"label": LABEL, "rate": RATE, "burst_sym": nsym, "burst_us": us, "pct": PCT, "lq_mean": round(sum(lq) / len(lq), 1) if lq else -1,
         "uplinks": frames, "rx_ok": ok, "rx_crcfail": d(b_rx, a_rx, "crcFail"), "bursts": d(b_b, a_b, "bursts"),
         "decode": round(ok / frames, 3) if frames > 0 else -1}
    print(json.dumps(r), flush=True)
cmd(31012, 0, 0)
stop = True
