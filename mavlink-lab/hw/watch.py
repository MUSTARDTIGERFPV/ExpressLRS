#!/usr/bin/env python3
"""Log the 1 Hz bench lines of both boards with timestamps (and keep the TX alive with GCS heartbeats).

usage: watch.py TXPORT RXPORT SECONDS [LOG] [PINS]   prints '#TX'/'#RX' state lines; full log to LOG (default watch.log)
PINS: "t:rate,t:rate,..." sends the MLINK pin-rate command (rate -1 = auto) into the TX at t seconds
Opening the ports resets both boards.
"""
import sys, time, threading, serial

txp, rxp, secs = sys.argv[1], sys.argv[2], float(sys.argv[3])
logp = sys.argv[4] if len(sys.argv) > 4 else "watch.log"
pins = []
if len(sys.argv) > 5 and sys.argv[5]:
    pins = sorted((float(a), int(b)) for a, b in (x.split(":") for x in sys.argv[5].split(",")))
from pymavlink.dialects.v20 import ardupilotmega as mavlink2
_mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)


def pin_frame(rate):
    return _mav.command_long_encode(0, 68, 31010, 0, float(rate), 0, 0, 0, 0, 0, 0).pack(_mav)


def hb(sysid, comp, typ):
    # MAVLink v2 HEARTBEAT (crc_extra 50)
    pl = bytes([0, 0, 0, 0, typ, 8, 0, 0, 3])
    f = bytearray([0xFD, 9, 0, 0, 0, sysid, comp, 0, 0, 0]) + pl
    crc = 0xFFFF
    for b in f[1:] + bytes([50]):
        t = b ^ (crc & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return bytes(f) + bytes([crc & 0xFF, crc >> 8])


ports = {}
for name, p in (("TX", txp), ("RX", rxp)):
    s = serial.Serial(p, 460800, timeout=0.05)
    s.dtr = False
    s.rts = False
    ports[name] = s
log = open(logp, "w", encoding="utf-8")
t0 = time.time()
bufs = {"TX": b"", "RX": b""}
nexthb = 0
while time.time() - t0 < secs:
    now = time.time()
    while pins and now - t0 >= pins[0][0]:
        r = pins.pop(0)[1]
        for _ in range(3):
            ports["TX"].write(pin_frame(r))
        log.write(f"{now - t0:7.2f} PIN {r}\n")
        print(f"{now - t0:7.2f} PIN {r}", flush=True)
    if now >= nexthb:
        nexthb = now + 0.5
        ports["TX"].write(hb(255, 190, 6))
        ports["RX"].write(hb(1, 1, 2))
    for n, s in ports.items():
        bufs[n] += s.read(4096)
        while b"\n" in bufs[n]:
            line, bufs[n] = bufs[n].split(b"\n", 1)
            i = line.find(b"#")
            if i < 0:
                continue
            txt = line[i:].decode(errors="replace").strip()
            stamp = f"{now - t0:7.2f} {n}"
            log.write(f"{stamp} {txt}\n")
            if txt.startswith("#TX ") or txt.startswith("#RX "):
                print(stamp, txt, flush=True)
log.close()
