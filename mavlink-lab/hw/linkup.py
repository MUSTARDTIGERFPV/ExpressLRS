#!/usr/bin/env python3
"""Link-up timing on the bench pair, without the bridge: reset a board, then time connect and the climb to M20.

  linkup.py TXCOM RXCOM SCENARIO [--reps N]
  scenarios:
    both    reset both boards together (cold start)
    rx      reset the RX only (link up first)
    tx      reset the TX only (link up first)
    fadeS   injected 100 % loss for S seconds on a running link (TX drops its uplinks and the downlinks it hears)

Reads the 1 Hz '#TX'/'#RX' bench lines (so times are +-1 s) and prints one JSON line per run:
  t_conn_tx / t_conn_rx: seconds from the event until that side reports cs=0
  t_m20: seconds until both report rate=10; rates: the TX's rate sequence after the event
The TX only starts its radio once something writes to its UART: a heartbeat goes out every 0.5 s.
"""
import argparse, json, re, threading, time
import serial
from pymavlink.dialects.v20 import ardupilotmega as mav

LINE = re.compile(rb"#(TX|RX) t=\d+ cs=(\d+) rate=(\d+)")


class Board:
    def __init__(self, name, port):
        self.name = name
        self.s = serial.Serial(port, 460800, timeout=0.05)
        self.s.dtr = False; self.s.rts = False
        self.buf = b""
        self.events = []  # (time, cs, rate)
        self.lock = threading.Lock()
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        while True:
            try:
                d = self.s.read(4096)
            except Exception:
                time.sleep(0.05); continue
            if not d:
                continue
            self.buf = (self.buf + d)[-8192:]
            while True:
                m = LINE.search(self.buf)
                if not m:
                    break
                with self.lock:
                    self.events.append((time.time(), int(m.group(2)), int(m.group(3))))
                self.buf = self.buf[m.end():]

    def reset(self):
        self.s.rts = True; time.sleep(0.1); self.s.rts = False  # EN low then high (DTR stays released: normal boot)

    def last(self):
        with self.lock:
            return self.events[-1] if self.events else (0, -1, -1)

    def since(self, t0):
        with self.lock:
            return [e for e in self.events if e[0] >= t0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tx"); ap.add_argument("rx"); ap.add_argument("scenario")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=60)
    a = ap.parse_args()
    tx, rx = Board("tx", a.tx), Board("rx", a.rx)
    mv = mav.MAVLink(None, srcSystem=255, srcComponent=190)
    stop = False
    wlock = threading.Lock()  # heartbeats and commands share the TX port: interleaved bytes garble both

    def txw(b):
        with wlock:
            tx.s.write(b)

    def hb():
        while not stop:
            try:
                txw(mv.heartbeat_encode(6, 8, 0, 0, 0).pack(mv))
            except Exception:
                pass
            time.sleep(0.5)
    threading.Thread(target=hb, daemon=True).start()

    def loss(pct):
        msg = mv.command_long_encode(0, 68, 31011, 0, float(pct), 0, 0, 0, 0, 0, 0)
        for _ in range(3):
            txw(msg.pack(mv)); time.sleep(0.05)

    def wait_up(tmo=90):
        end = time.time() + tmo
        while time.time() < end:
            if tx.last()[1:] == (0, 10) and rx.last()[1:] == (0, 10):
                return True
            time.sleep(0.2)
        return False

    for rep in range(a.reps):
        if a.scenario != "both" and not wait_up():
            print(json.dumps({"scenario": a.scenario, "rep": rep, "error": "link not up at M20 before the event"}))
            continue
        time.sleep(2)
        t0 = time.time()
        if a.scenario == "both":
            tx.reset(); rx.reset()
        elif a.scenario == "rx":
            rx.reset()
        elif a.scenario == "tx":
            tx.reset()
        elif a.scenario.startswith("fade"):
            secs = float(a.scenario[4:])
            loss(100); time.sleep(secs); loss(0)
        time.sleep(1.5)  # let the boards' old lines drain
        res = {"scenario": a.scenario, "rep": rep}
        end = t0 + a.timeout
        while time.time() < end:
            ev_tx, ev_rx = tx.since(t0 + 1.0), rx.since(t0 + 1.0)
            up_tx = next((e[0] for e in ev_tx if e[1] == 0), None)
            up_rx = next((e[0] for e in ev_rx if e[1] == 0), None)
            # M20 on both, after each side was last seen not connected or on another rung
            lost_tx = [e for e in ev_tx if e[1] != 0 or e[2] != 10]
            if up_tx and up_rx and lost_tx and tx.last()[1:] == (0, 10) and rx.last()[1:] == (0, 10):
                res["t_conn_tx"] = round(up_tx - t0, 1)
                res["t_conn_rx"] = round(up_rx - t0, 1)
                first20 = next(e[0] for e in ev_tx if e[0] > lost_tx[-1][0] and e[1:] == (0, 10))
                res["t_m20"] = round(first20 - t0, 1)
                break
            if not lost_tx and ev_tx and time.time() - t0 > 8 and tx.last()[1:] == (0, 10):
                res["never_lost"] = True  # a short fade the grace period rode through
                break
            time.sleep(0.2)
        else:
            res["error"] = "timeout"
        seq = []
        for e in tx.since(t0):
            if not seq or seq[-1] != (e[1], e[2]):
                seq.append((e[1], e[2]))
        res["tx_seq"] = ["cs%d/r%d" % x for x in seq]
        print(json.dumps(res), flush=True)
    stop = True


if __name__ == "__main__":
    main()
