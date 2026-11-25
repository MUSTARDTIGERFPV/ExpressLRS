#!/usr/bin/env python3
"""Print a compact timeline of a linkemu MLINK stats file. usage: emustats.py /tmp/linkemu_X.jsonl [every]"""
import json, sys

L = [json.loads(l) for l in open(sys.argv[1])]
step = int(sys.argv[2]) if len(sys.argv) > 2 else 10
for r in L[::step] + [L[-1]]:
    a, g = r["air"], r["gnd"]
    print("t=%5.0f up %5d/%5d dn %5d/%5d airRel=%5d gndRel=%5d | air sent=%5d retx=%5d dup=%5d relOut=%6d | "
          "gnd sent=%5d retx=%5d dup=%5d relOut=%6d strSent=%6d" % (
              r["t"], r["upOk"], r["upTot"], r["downOk"], r["downTot"], r["airRelBacklog"], r["gndRelBacklog"],
              a["segSent"], a["segRetx"], a["segDup"], a["relOut"], g["segSent"], g["segRetx"], g["segDup"], g["relOut"],
              a["strSent"]))
