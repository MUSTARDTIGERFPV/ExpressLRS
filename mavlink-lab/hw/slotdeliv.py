#!/usr/bin/env python3
"""From pcr_burst.py DUMP output: downlink delivery by slot kind (announced grant vs default after a missed one)."""
import re, sys
a = b = None
for l in sys.stdin:
    t = re.search(r'#TXP .*?rcvA=(\d+) rcvD=(\d+)', l); r = re.search(r'\| txPlain.*?slotA=(\d+) slotD=(\d+)', l)
    if t and r:
        v = list(map(int, r.groups() + t.groups()))
        a = a or v; b = v
d = [y - x for x, y in zip(a, b)]
print('announced slot: sent %d arrived %d (%.0f%%) | default slot: sent %d arrived %d (%.0f%%)' % (d[0], d[2], 100 * d[2] / max(1, d[0]), d[1], d[3], 100 * d[3] / max(1, d[1])))
