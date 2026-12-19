#!/usr/bin/env python3
"""Bridge the bench radios to TCP (runs on Windows; WSL is in mirrored networking so 127.0.0.1 is shared).

  air:    RX COM <-> SITL SERIALn (tcp client, e.g. 127.0.0.1:5802)
  ground: TX COM <-> tcp server (e.g. :5820) for the GCS harness

Lines starting with '#' that arrive from a radio outside MAVLink frames are bench text (stats/logs): they are split
off to --log instead of being forwarded. Byte counters print every 5 s.
usage: bridge.py --air COM9 --sitl 127.0.0.1:5802 --ground COM41 --listen 5820 --baud 460800
"""
import argparse, select, socket, threading, time
import serial


class Pipe:
    def __init__(self, name, ser, log):
        self.name, self.ser, self.log = name, ser, log
        self.sock = None
        self.n_in = self.n_out = 0
        self.text = bytearray()
        self.rs = {}  # RADIO_STATUS txbuf -> count, radio -> tcp (air side: the flow gate's reports)
        self.mp = None

    def from_radio(self, d):
        # forward everything; also scrape '#...\n' bench lines that the firmware prints between frames
        self.n_in += len(d)
        if self.name == "air":
            if self.mp is None:
                from pymavlink.dialects.v20 import ardupilotmega as mav
                self.mp = mav.MAVLink(None); self.mp.robust_parsing = True
            try:
                for m in self.mp.parse_buffer(d) or []:
                    if m.get_msgId() == 109:
                        self.rs[m.txbuf] = self.rs.get(m.txbuf, 0) + 1
                        if self.log and m.txbuf < 50:
                            self.log.write(f"{time.time():.3f} air #BRS txbuf={m.txbuf}\n")
            except Exception:
                pass
        if self.sock:
            try:
                self.sock.sendall(d)
            except OSError:
                self.sock = None
        if self.log:
            # bench lines look like "#RX t=...\n"; '#' also occurs inside binary MAVLink, so match the whole shape
            self.text += d
            last = 0
            for m in BENCH_RE.finditer(self.text):
                self.log.write(f"{time.time():.3f} {self.name} {m.group(0).decode('ascii', 'replace')}")
                last = m.end()
            self.log.flush()
            self.text = self.text[last:][-400:]


# bench lines, and ESP32 crash / boot text (panics go out on UART0 = the MAVLink port, so a crash would otherwise
# vanish into SITL / the GCS)
BENCH_RE = __import__("re").compile(rb"#[A-Z]{2,4} [ -~]{0,400}\n|(?:Guru Meditation|Backtrace:|rst:0x|abort\(\)|PC  |EXCVADDR)[ -~]{0,300}\n")


def serial_reader(p):
    while True:
        try:
            d = p.ser.read(4096)
            if d:
                p.from_radio(d)
        except Exception as e:  # never let the pump die silently
            print(f"{p.name} reader error: {e!r}", flush=True)
            time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--air")
    ap.add_argument("--sitl", default="127.0.0.1:5802")
    ap.add_argument("--ground")
    ap.add_argument("--listen", type=int, default=5820)
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--log", default="bridge.log")
    # SITL's serial port is TCP with no baud limit: ArduPilot can dump a whole FTP burst (~500 KB) into the socket
    # before any RADIO_STATUS comes back, which a real FC UART (tx buffer ~1 KB) can't. Pace SITL -> RX like a UART:
    # small socket buffer, read only when the COM driver queue is nearly empty.
    ap.add_argument("--no-fc-pace", action="store_true")
    a = ap.parse_args()
    log = open(a.log, "a", encoding="utf-8")
    pipes = []
    if a.air:
        s = serial.Serial(a.air, a.baud, timeout=0.002)
        s.dtr = False; s.rts = False  # don't hold the ESP32 in reset
        p = Pipe("air", s, log)
        h, port = a.sitl.split(":")
        p.sock = socket.socket()
        if not a.no_fc_pace:
            p.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2048)
        p.sock.connect((h, int(port)))
        p.pace = not a.no_fc_pace
        p.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        pipes.append(p)
    gnd = None
    if a.ground:
        s = serial.Serial(a.ground, a.baud, timeout=0.002)
        s.dtr = False; s.rts = False
        gnd = Pipe("gnd", s, log)
        pipes.append(gnd)
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", a.listen))
        srv.listen(1)
    for p in pipes:
        threading.Thread(target=serial_reader, args=(p,), daemon=True).start()
    last = time.time()
    while True:
        rl = [p.sock for p in pipes if p.sock and not (getattr(p, "pace", False) and p.ser.out_waiting > 128)]
        rl += [srv] if gnd else []
        throttled = any(p.sock and getattr(p, "pace", False) and p.sock not in rl for p in pipes)
        if rl:
            r, _, _ = select.select(rl, [], [], 0.001 if throttled else 0.05)
        else:  # Windows select() rejects an empty list (air paced, no ground)
            time.sleep(0.001); r = []
        for x in r:
            if gnd and x is srv:
                c, _ = srv.accept()
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                gnd.sock = c
                continue
            p = next((p for p in pipes if p.sock is x), None)
            if p is None:
                continue
            try:
                d = x.recv(128 if getattr(p, "pace", False) else 4096)
            except OSError:
                d = b""
            if not d:
                if p is gnd:
                    gnd.sock = None
                else:
                    raise SystemExit(f"{p.name}: tcp closed")
                continue
            p.n_out += len(d)
            p.ser.write(d)
        if time.time() - last > 5:
            last = time.time()
            print(" | ".join(f"{p.name}: radio->tcp {p.n_in} tcp->radio {p.n_out} rs={p.rs}" for p in pipes), flush=True)
            if log:
                log.write(f"{time.time():.3f} bridge #BRG " + " ".join(f"{p.name} in={p.n_in} out={p.n_out} rs={p.rs}" for p in pipes) + "\n"); log.flush()


if __name__ == "__main__":
    main()
