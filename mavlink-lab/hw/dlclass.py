#!/usr/bin/env python3
"""From pcr_burst.py DUMP output: downlink delivery by class (this frame's uplink processed? x default slot?)."""
import re, sys
a = b = None
for l in sys.stdin:
    t = re.search(r'#TXP .*?cls=([\d,]+)', l); r = re.search(r'\| txPlain.*?cls=([\d,]+)', l)
    if t and r:
        v = [int(x) for x in r.group(1).split(',')[:4]] + [int(x) for x in t.group(1).split(',')[4:]]
        a = a or v; b = v
d = [y - x for x, y in zip(a, b)]
for i, name in enumerate(["uplink missed, announced slot", "uplink missed, default slot", "uplink got, announced slot", "uplink got, default slot"]):
    print('%-32s sent %4d arrived %4d (%3.0f%%)' % (name, d[i], d[4 + i], 100 * d[4 + i] / max(1, d[i])))
