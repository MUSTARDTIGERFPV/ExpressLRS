#!/usr/bin/env python3
"""Per loss step: rates the link sat on (share of RX status lines), RX link drops, switches scheduled vs applied.
usage: autorate_steps.py TAG"""
import collections, os, re, sys

TAG = sys.argv[1]
D = os.path.dirname(os.path.abspath(__file__))
marks = [l.split() for l in open(os.path.join(D, f"{TAG}_marks.txt"))]
marks = [(int(a), float(b)) for a, b in marks]
ev = []
for l in open(os.path.join(D, f"bridge_{TAG}.log"), "rb"):
    m = re.match(rb"(\d+\.\d+) (gnd|air) #(RX|TXW|TXL) (.*)", l)
    if m:
        ev.append((float(m[1]), m[3].decode(), m[4].decode()))
for i, (loss, t0) in enumerate(marks):
    t1 = marks[i + 1][1] if i + 1 < len(marks) else 1e12
    rates, drops, prev_cs, sw, anns = collections.Counter(), 0, 0, [], set()
    for t, k, rest in ev:
        if not (t0 <= t < t1):
            continue
        if k == "RX":
            m = re.search(r"cs=(\d+) rate=(\d+)", rest)
            cs, r = int(m[1]), int(m[2])
            if cs == 0:
                rates[r] += 1
            if cs != 0 and prev_cs == 0:
                drops += 1
            prev_cs = cs
        elif k == "TXW":
            m = re.search(r"sched=(\d+) ign=\d+ appl=(\d+)", rest)
            sw.append((int(m[1]), int(m[2])))
        elif k == "TXL":
            m = re.search(r"ann=(\d+)", rest)
            if m:
                anns.add(int(m[1]))
    n = sum(rates.values()) or 1
    share = " ".join(f"{r}:{100 * c // n}%" for r, c in sorted(rates.items()))
    s = f"sched {sw[-1][0] - sw[0][0]} appl {sw[-1][1] - sw[0][1]}" if sw else ""
    print(f"loss {loss:3d}%  rates {share:30s} drops {drops}  {s}  ann {sorted(anns)}")
