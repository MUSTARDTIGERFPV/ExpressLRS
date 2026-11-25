#!/usr/bin/env python3
"""Which LoRa coding policy per ladder rung, under the physics PHY (mlsim --phy ber)?

For each rung of the current ladder (SF/BW/frame/128 B), score fixed CRs and per-packet CR policies with sweep.cost()
over signal levels spanning the rung's useful range (relative to the rung's table sensitivity), 4 seeds each.
usage: cr_study.py OUT.jsonl [impl_dB]
"""
import json, sys
import sweep

RUNGS = [  # name, sf, bw, frame_us, table sensitivity (dBm, as built)
    ("M20", 5, 812500, 20000, -107),
    ("M60", 6, 406250, 60000, -112),
    ("M100", 7, 406250, 100000, -114),
    ("M150", 8, 406250, 150000, -117),
]
# label, base CR index (1 = 4/5 .. 4 = 4/8), extra mlsim args
POLICIES = [
    ("4/5", 1, []),
    ("4/6", 2, []),
    ("4/7", 3, []),
    ("4/8", 4, []),
    ("4/7+pcr4", 3, ["--pcr", "4:1"]),   # 4/5 when the reported margin is >= 4 dB
    ("4/7+pcr8", 3, ["--pcr", "8:1"]),
]
REL = [15, 8, 4, 2, 0, -2]   # uplink level relative to the table sensitivity (downlink is 6 dB weaker: --asym)
SEEDS = [1, 2, 3, 4]


def main():
    out = sys.argv[1]
    impl = sys.argv[2] if len(sys.argv) > 2 else "5"
    sweep.snapshot()
    jobs, keys = [], []
    for name, sf, bw, fr, sens in RUNGS:
        for pl, cr, extra in POLICIES:
            m = sweep.mode_str(sf, bw, cr, fr, 128)
            for rel in REL:
                for seed in SEEDS:
                    jobs.append(["--cap", sweep.CAPS + "/mp.bin", "--mode", m, "--scen", f"static:{sens + rel}", "--phy", "ber",
                                 "--impl", impl, "--seed", str(seed), "--work", "mixed:240", "--label", name] + extra)
                    keys.append((name, pl, rel, seed))
    rows = sweep.run_many(jobs, workers=12)
    with open(out, "w") as f:
        for k, r in zip(keys, rows):
            f.write(json.dumps({"rung": k[0], "policy": k[1], "rel": k[2], "seed": k[3], "cost": sweep.cost(r), "res": r}) + "\n")
    agg = {}
    for k, r in zip(keys, rows):
        agg.setdefault((k[0], k[1], k[2]), []).append(sweep.cost(r))
    for name, *_ in RUNGS:
        print(f"\n{name}  (cost, lower is better; columns = dB above the table sensitivity)")
        print("  policy    " + "".join(f"{r:>8}" for r in REL))
        for pl, *_ in POLICIES:
            print(f"  {pl:9s} " + "".join(f"{sum(agg[(name, pl, r)]) / len(agg[(name, pl, r)]):8.1f}" for r in REL))


if __name__ == "__main__":
    main()
