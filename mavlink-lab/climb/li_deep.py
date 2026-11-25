#!/usr/bin/env python3
"""Interleaving vs interference bursts, per ladder rung (mlsim --phy ber, symbol-level Monte Carlo).

Policies: CR 4/5, CR 4/7 (normal interleaving), long interleaving 4/8 at depth 4/8/16 (the SX1280's real LI depth is
undocumented, so it is swept). Channel: +8 dB above the rung's table sensitivity, with Poisson bursts of the given rate
and length (Wi-Fi-like short bursts and longer ones).
usage: li_study.py OUT.jsonl"""
import json, sys
import sweep

RUNGS = [("M20", 5, 812500, 20000, -107), ("M60", 6, 406250, 60000, -112), ("M100", 7, 406250, 100000, -114),
         ("M150", 8, 406250, 150000, -117)]
POLICIES = [("4/7", 3, 0, 8), ("4/8", 4, 0, 8), ("LI d16", 4, 1, 16), ("LI d32", 4, 1, 32), ("LI d64", 4, 1, 64), ("LI d128", 4, 1, 128)]
INTF = [("clean", "0:1000"), ("5/s 1ms", "5:1000"), ("5/s 3ms", "5:3000"), ("5/s 8ms", "5:8000")]
SEEDS = [1, 2, 3, 4]


def main():
    out = sys.argv[1]
    sweep.snapshot()
    jobs, keys = [], []
    for name, sf, bw, fr, sens in RUNGS:
        for pl, cr, li, d in POLICIES:
            m = sweep.mode_str(sf, bw, cr, fr, 128, li=li)
            for il, intf in INTF:
                for seed in SEEDS:
                    jobs.append(["--cap", sweep.CAPS + "/mp.bin", "--mode", m, "--scen", f"static:{sens + 8}", "--phy", "ber",
                                 "--impl", "5", "--seed", str(seed), "--work", "mixed:240", "--intf", intf, "--lidepth", str(d)])
                    keys.append((name, pl, il))
    rows = sweep.run_many(jobs, workers=12)
    with open(out, "w") as f:
        for k, r in zip(keys, rows):
            f.write(json.dumps({"rung": k[0], "policy": k[1], "intf": k[2], "cost": sweep.cost(r), "res": r}) + "\n")
    agg = {}
    for k, r in zip(keys, rows):
        agg.setdefault(k, []).append(r)
    mean = lambda v: sum(v) / len(v) if v else float("nan")
    for name, *_ in RUNGS:
        print(f"\n{name} at +8 dB   cost (att Hz)   lower cost is better")
        print("  policy      " + "".join(f"{il:>18}" for il, _ in INTF))
        for pl, *_ in POLICIES:
            cells = []
            for il, _ in INTF:
                rs = agg[(name, pl, il)]
                ok = [r for r in rs if r]
                cells.append(f"{mean([sweep.cost(r) for r in rs]):8.1f} ({mean([r['att_hz'] for r in ok]):4.1f})")
            print(f"  {pl:11s} " + "".join(f"{c:>18}" for c in cells))


if __name__ == "__main__":
    main()
