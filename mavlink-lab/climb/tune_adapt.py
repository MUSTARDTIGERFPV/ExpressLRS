#!/usr/bin/env python3
"""Tune MLINK link adaptation on fly-out/fly-back sweeps (coordinate-descent hill climb).

usage: tune_adapt.py ladder.json K [rounds]
"""
import json, sys
import sweep

# stay inside the slowest rate's range: past it every policy loses the link and the score says nothing about adapting
SCENS = ["sweep:-80:-112:120", "sweep:-92:-110:40", "ramp:-85:-112:150"]
SEEDS = (1, 2, 3)


def adapt_cost(d):
    if d is None:
        return 1e3
    # time-averaged freshness (p95 only sees the worst moments of a sweep, where every policy is on the slowest rate)
    att = d.get("att_age_mean", -1)
    att = att if att >= 0 else 5000
    sent = max(1, d["cmd_sent"])
    pps = d.get("param_cum", 0) / max(1.0, d["simS"])   # bulk throughput (params/s) over the whole sweep
    return (att / 50 + 40 * d["cmd_lost"] / sent + 20 * min(d["max_down_gap"], 10)
            + 5 * d["resyncs"] + 0.2 * d["switches"] - 6 * pps)


def evaluate(modes, p, cap="light"):
    jobs = []
    for sc in SCENS:
        for s in SEEDS:
            a = ["--cap", f"{sweep.CAPS}/{cap}.bin", "--work", "mixed:240", "--scen", sc, "--seed", str(s), "--intf", "2:2000",
                 "--adapt", f"{p['down']}:{p['up']}:{p['lq']}:{p['hold']}:{p['ann']}:{p['lqup']}"]
            for m in modes:
                a += ["--mode", m]
            jobs.append(a)
    rows = sweep.run_many(jobs)
    return sum(adapt_cost(d) for d in rows) / len(rows), rows


STEPS = {"down": [0, 1, 2, 3, 4, 6, 8], "up": [4, 6, 8, 10, 12, 15], "lq": [50, 60, 70, 75, 80, 90],
         "hold": [1000, 2000, 3000, 5000, 8000], "ann": [3, 5, 8, 12], "lqup": [70, 80, 85, 90, 95]}

if __name__ == "__main__":
    sweep.snapshot()
    lad = json.load(open(sys.argv[1]))
    modes = lad["ladders"][sys.argv[2]]["modes"]
    rounds = int(sys.argv[3]) if len(sys.argv) > 3 else 2
    p = {"down": 3, "up": 9, "lq": 75, "hold": 3000, "ann": 8, "lqup": 85}
    best, _ = evaluate(modes, p)
    print(f"start {best:.1f} {p}", flush=True)
    for r in range(rounds):
        for k, vals in STEPS.items():
            for v in vals:
                if v == p[k]:
                    continue
                q = dict(p, **{k: v})
                c, _ = evaluate(modes, q)
                if c < best - 0.5:
                    best, p = c, q
                    print(f"  r{r} {k}={v} -> {best:.1f}", flush=True)
        print(f"round {r}: {best:.1f} {p}", flush=True)
    c, rows = evaluate(modes, p)
    for d in rows[:3]:
        print({k: d[k] for k in ("scen", "att_age_p95", "cmd_lost", "cmd_sent", "max_down_gap", "switches", "resyncs", "mode_frac")})
    json.dump({"params": p, "cost": best, "modes": modes}, open(sys.argv[1].replace(".json", f"_adapt{sys.argv[2]}.json"), "w"), indent=1)
