#!/usr/bin/env python3
"""Link-up soak: random events on the bench pair, forever (or --minutes), one JSON line per event.

  soak.py TXCOM RXCOM [--minutes M] [--seed S]
  events: cold (reset both), rx (reset RX), tx (reset TX), fadeS (injected 100 % loss for S s, S in 1..20)

Each line: event, t_up (s from the event's end until both sides report connected), t_m20 (until both on M20),
or fail=true when the link stayed down for 60 s. On a failure the last 40 bench lines are written to
soak_fail_<n>.log and both boards are reset so the soak carries on.
"""
import argparse, json, os, random, re, threading, time
import serial
from pymavlink.dialects.v20 import ardupilotmega as mav

HERE = os.path.dirname(os.path.abspath(__file__))
LINE = re.compile(rb"#(TX|RX) t=\d+ cs=(\d+) rate=(\d+)")


class Board:
    def __init__(self, name, port):
        self.name = name
        self.s = serial.Serial(port, 460800, timeout=0.05)
        self.s.dtr = False; self.s.rts = False
        self.buf = b""
        self.state = (0, -1, -1)
        self.tail = []
        self.wlock = threading.Lock()
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        while True:
            try:
                d = self.s.read(4096)
            except Exception:
                time.sleep(0.05); continue
            if not d:
                continue
            self.buf = (self.buf + d)[-16384:]
            while b"\n" in self.buf:
                l, self.buf = self.buf.split(b"\n", 1)
                i = l.find(b"#")
                if i >= 0:
                    txt = l[i:i + 200].decode("ascii", "replace")
                    self.tail = (self.tail + ["%.1f %s %s" % (time.time(), self.name, txt)])[-40:]
                m = LINE.search(l)
                if m:
                    self.state = (time.time(), int(m.group(2)), int(m.group(3)))

    def write(self, b):
        with self.wlock:
            self.s.write(b)

    def reset(self):
        self.s.rts = True; time.sleep(0.1); self.s.rts = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tx"); ap.add_argument("rx")
    ap.add_argument("--minutes", type=float, default=600)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    random.seed(a.seed)
    tx, rx = Board("tx", a.tx), Board("rx", a.rx)
    mv = mav.MAVLink(None, srcSystem=255, srcComponent=190)

    def hb():
        while True:
            try:
                tx.write(mv.heartbeat_encode(6, 8, 0, 0, 0).pack(mv))
            except Exception:
                pass
            time.sleep(0.5)
    threading.Thread(target=hb, daemon=True).start()

    def loss(p):
        m = mv.command_long_encode(0, 68, 31011, 0, float(p), 0, 0, 0, 0, 0, 0).pack(mv)
        for _ in range(3):
            tx.write(m); time.sleep(0.05)

    def both(cs, rate=None):
        ok = lambda st: st[1] == cs and (rate is None or st[2] == rate) and time.time() - st[0] < 2.5
        return ok(tx.state) and ok(rx.state)

    def wait(pred, tmo):
        end = time.time() + tmo
        while time.time() < end:
            if pred():
                return True
            time.sleep(0.1)
        return False

    t_end = time.time() + a.minutes * 60
    nfail = 0
    tx.reset(); rx.reset()
    wait(lambda: both(0, 10), 90)
    while time.time() < t_end:
        if not wait(lambda: both(0, 10), 90):
            tx.reset(); rx.reset(); wait(lambda: both(0, 10), 90)
            continue
        time.sleep(random.uniform(1, 5))
        ev = random.choice(["cold", "rx", "tx", "fade", "fade", "fade"])
        if ev == "fade":
            secs = random.choice([1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20])
            ev = "fade%d" % secs
            loss(100); time.sleep(secs); loss(0)
        elif ev == "cold":
            tx.reset(); rx.reset()
        elif ev == "rx":
            rx.reset()
        else:
            tx.reset()
        t0 = time.time()
        time.sleep(2.6)  # old state lines go stale
        res = {"t": time.strftime("%H:%M:%S"), "event": ev}
        if wait(lambda: both(0), 60 - 2.6):
            res["t_up"] = round(time.time() - t0, 1)
            if wait(lambda: both(0, 10), 30):
                res["t_m20"] = round(time.time() - t0, 1)
        else:
            nfail += 1
            res["fail"] = True
            with open(os.path.join(HERE, "soak_fail_%d.log" % nfail), "w") as f:
                f.write("\n".join(sorted(tx.tail + rx.tail)))
            loss(0)
            tx.reset(); rx.reset()
        print(json.dumps(res), flush=True)


if __name__ == "__main__":
    main()
