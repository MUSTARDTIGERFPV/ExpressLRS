#!/usr/bin/env python3
"""Summarize pcr_burst.py DUMP output: delivery of downlinks the RX sent right after missing an uplink vs normal ones.
usage: DUMP=1 python pcr_burst.py ... | python aftermiss.py"""
import re, sys
prev = None; tot = [0] * 4
for l in sys.stdin:
    t = re.search(r'#TXP txPlain=(\d+) txLi=(\d+) rxPlain=(\d+) rxLi=(\d+).*?fbL=(\d+)', l)
    r = re.search(r'\| txPlain=(\d+) txLi=(\d+) rxPlain=(\d+) rxLi=(\d+).*?sM=(\d+)', l)
    if not (t and r):
        continue
    v = list(map(int, t.groups() + r.groups()))
    if prev:
        d = [a - b for a, b in zip(v, prev)]
        tot[0] += d[9]; tot[1] += d[4]; tot[2] += d[5] + d[6] - d[9]; tot[3] += d[2] + d[3] - d[4]
    prev = v
print('after-miss downlinks: sent %d arrived %d (%.0f%%) | normal: sent %d arrived %d (%.0f%%)' % (
    tot[0], tot[1], 100 * tot[1] / max(1, tot[0]), tot[2], tot[3], 100 * tot[3] / max(1, tot[2])))
