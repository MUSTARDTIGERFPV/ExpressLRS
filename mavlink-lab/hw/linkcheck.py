#!/usr/bin/env python3
"""Quick over-the-air check: heartbeats into the TX, read '#TX'/'#RX' bench lines from both boards.
usage: linkcheck.py TXCOM RXCOM [seconds]"""
import re, sys, threading, time
import serial


def crc(b, c=0xFFFF):
    for x in b:
        t = x ^ (c & 0xFF); t = (t ^ (t << 4)) & 0xFF
        c = (c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
    return c & 0xFFFF


def hb(sysid, comp, typ):
    h = bytes([0xFD, 9, 0, 0, 0, sysid, comp, 0, 0, 0]) + bytes([0, 0, 0, 0, typ, 3, 0, 0, 3])
    c = crc(h[1:] + bytes([50]))
    return h + bytes([c & 0xFF, c >> 8])


txp, rxp = sys.argv[1], sys.argv[2]
secs = float(sys.argv[3]) if len(sys.argv) > 3 else 10
ports = {}
for name, p in (("TX", txp), ("RX", rxp)):
    s = serial.Serial(); s.port = p; s.baudrate = 460800; s.timeout = 0.1; s.dtr = False; s.rts = False; s.open()
    ports[name] = s
bufs = {"TX": b"", "RX": b""}
t0 = time.time()
while time.time() - t0 < secs:
    ports["TX"].write(hb(255, 190, 6))   # GCS heartbeat into the ground side
    ports["RX"].write(hb(1, 1, 2))       # "FC" heartbeat into the air side
    for n, s in ports.items():
        bufs[n] += s.read(4096)
    time.sleep(0.2)
for n in ("TX", "RX"):
    lines = re.findall(rb"#[A-Z]+[^\n]*", bufs[n])
    print(f"{n}: {len(bufs[n])} bytes")
    for l in lines[-6:]:
        print("  ", l.decode(errors="replace"))
    # MAVLink frames seen (heartbeats relayed from the other side)
    print("   v2 frames:", bufs[n].count(b"\xfd"))
