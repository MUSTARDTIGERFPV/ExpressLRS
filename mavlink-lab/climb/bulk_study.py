#!/usr/bin/env python3
"""RAM diet: how small can the air side's bulk lane be? mlsim built per size (flow gate thresholds scale with it:
hi = 3/4, lo = 1/2), default workload (tel, cmd, full param list, mission), per rung at +8 dB.
usage (in WSL): bulk_study.py OUT.jsonl"""
import json, os, subprocess, sys
import sweep

HERE = os.path.dirname(os.path.abspath(__file__))
EMU = os.path.join(HERE, "..", "emu")
SIZES = [4096, 8192, 16384, 32768, 61440]
RUNGS = [("M20", 5, 812500, 3, 20000, -107), ("M60", 6, 406250, 7, 60000, -112), ("M100", 7, 406250, 7, 100000, -114)]
SEEDS = [1, 2, 3]


def main():
    out = sys.argv[1]
    rows = []
    for size in SIZES:
        binp = f"/tmp/mlsim_bulk{size}"
        subprocess.check_call(["g++", "-O2", "-std=c++17", f"-DMLINK_REL_TX_BUF_LO={size}", "-I../../src/lib/MLINK", "-o", binp,
                               "mlsim.cpp", "../../src/lib/MLINK/mlink.cpp"], cwd=EMU)
        sweep.MLSIM = binp
        jobs, keys = [], []
        for name, sf, bw, cr, fr, sens in RUNGS:
            li = 1 if cr == 7 else 0
            m = sweep.mode_str(sf, bw, 4 if li else cr, fr, 128, li=li)
            for seed in SEEDS:
                jobs.append(["--cap", sweep.CAPS + "/mp.bin", "--mode", m, "--scen", f"static:{sens + 8}", "--phy", "ber", "--impl", "5",
                             "--seed", str(seed), "--flow-hi", str(size * 3 // 4), "--flow-lo", str(size // 2)])
                keys.append(name)
        for k, r in zip(keys, sweep.run_many(jobs, workers=12)):
            rows.append({"size": size, "rung": k, "cost": sweep.cost(r), "res": r})
    with open(out, "w") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")
    mean = lambda v: sum(v) / len(v) if v else float("nan")
    print(f"{'bulk':>6} " + "".join(f"{n:>26}" for n, *_ in RUNGS))
    print(f"{'':>6} " + "".join(f"{'cost  param_s  att95':>26}" for _ in RUNGS))
    for size in SIZES:
        cells = []
        for n, *_ in RUNGS:
            rs = [r for r in rows if r["size"] == size and r["rung"] == n]
            ok = [r["res"] for r in rs if r["res"]]
            cells.append(f"{mean([r['cost'] for r in rs]):6.1f} {mean([o['param_s'] for o in ok]):7.1f} {mean([o['att_age_p95'] for o in ok]):6.0f}")
        print(f"{size:>6} " + "".join(f"{c:>26}" for c in cells))


if __name__ == "__main__":
    main()
