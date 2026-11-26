#!/usr/bin/env python3
"""Per-packet CR under a co-located burst source: fixed burst length, sweep the share of uplinks it hits, and measure
uplink bytes the RX decodes per second (#RXP rxB), decode rate, and how many uplinks the TX sent plain (#TXP).
Needs the BENCH burst build (TX -DMLINK_BENCH_BURST -DMLINK_BENCH_PADUP; LI configured on both, MLINK_PCR 0/1/2).

usage: pcr_burst.py TXPORT RXPORT LABEL [rate] [burst_sym] [settle_s] [measure_s] [up|dl] [pcts]
(dl: TX built with -DMLINK_BENCH_BURST_DL, RX with -DMLINK_BENCH_PADDN; the downlink is measured at the TX)
(adapted from burst_sweep.py:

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
BSYM = float(sys.argv[5]) if len(sys.argv) > 5 else 3
SETTLE = float(sys.argv[6]) if len(sys.argv) > 6 else 3
MEAS = float(sys.argv[7]) if len(sys.argv) > 7 else 20
RATES = {10: (5, 812500), 11: (6, 406250), 12: (7, 406250), 13: (8, 406250)}
sf, bw = RATES[RATE]
TS = (1 << sf) * 1e6 / bw
DIR = sys.argv[8] if len(sys.argv) > 8 else "up"
PCTS = [int(x) for x in sys.argv[9].split(',')] if len(sys.argv) > 9 else [0, 10, 25, 50, 100]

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

print(f"# {LABEL}: rate {RATE} (SF{sf}, {bw / 1000:.0f} kHz), symbol {TS:.0f} us, {BSYM} symbol bursts", flush=True)
us = int(BSYM * TS)
if os.environ.get("LOSS"):
    cmd(31011, int(os.environ["LOSS"]))  # bench: injected loss % instead of (or with) bursts
for pct in PCTS:
    cmd(31012, us if pct else 0, pct)
    time.sleep(SETTLE)
    ta = time.time()
    a = {k: kv(last(n, t, ta - 1.5)) for k, n, t in (("rxd", "rx", "#RXD"), ("rxp", "rx", "#RXP"), ("txp", "tx", "#TXP"), ("txl", "tx", "#TXL"))}
    lq = []
    while time.time() - ta < MEAS:
        time.sleep(1)
        if os.environ.get("DUMP"):
            print("   ", (last("tx", "#TXP", time.time() - 1.2) or "").strip(), "|", (last("rx", "#RXP", time.time() - 1.2) or "").strip()[5:], "|", (last("rx", "#RXD", time.time() - 1.2) or "").strip()[5:45], "|", (last("rx", "#RXF", time.time() - 1.2) or "").strip(), "|", (last("tx", "#TXL", time.time() - 1.2) or "").strip()[:70], "|", (last("rx", "#RXC", time.time() - 1.2) or "").strip(), "|", (last("tx", "#TXT", time.time() - 1.2) or "").strip(), "|", (last("rx", "#RXT", time.time() - 1.2) or "").strip(), "|", (last("tx", "#TXB", time.time() - 1.2) or "").strip(), flush=True)
        l = last("rx", "#RX t=", time.time() - 1.2)
        if l:
            lq.append(int(kv(l).get("lq", 0)))
    tb = time.time()
    b = {k: kv(last(n, t, tb - 1.5)) for k, n, t in (("rxd", "rx", "#RXD"), ("rxp", "rx", "#RXP"), ("txp", "tx", "#TXP"), ("txl", "tx", "#TXL"))}
    d = lambda k, f: int(b[k].get(f, 0)) - int(a[k].get(f, 0))
    frames, ok = d("txl", "frames"), d("rxd", "mlinkOk")
    tp, tl = d("txp", "txPlain"), d("txp", "txLi")
    kb = d("rxp", "rxB")
    if DIR == "dl":
        # downlinks: sent by the RX (its #RXP tx counters), decoded at the TX (#TXP rx counters)
        ok = d("txp", "rxPlain") + d("txp", "rxLi")
        tp, tl = d("rxp", "txPlain"), d("rxp", "txLi")
        kb = d("txp", "rxB")
    r = {"label": LABEL, "dir": DIR, "rate": RATE, "burst_sym": BSYM, "burst_us": us, "pct": pct, "lq_mean": round(sum(lq) / len(lq), 1) if lq else -1,
         "uplinks": frames, "rx_ok": ok, "rx_crcfail": d("rxd", "crcFail"), "decode": round(ok / frames, 3) if frames > 0 else -1,
         "plain_frac": round(tp / (tp + tl), 3) if tp + tl > 0 else -1, "to_li": d("rxp" if DIR == "dl" else "txp", "toLi"),
         "kbps": round(kb * 8 / (tb - ta) / 1000, 2), "secs": round(tb - ta, 1)}
    print(json.dumps(r), flush=True)
cmd(31012, 0, 0)
stop = True
