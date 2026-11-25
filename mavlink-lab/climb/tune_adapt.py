#!/usr/bin/env python3
"""Tune MLINK link adaptation on fly-out/fly-back sweeps (coordinate-descent hill climb).

usage: tune_adapt.py ladder.json K [rounds]
"""
import json, sys
import sweep

SCENS = ["sweep:-80:-120:120", "sweep:-90:-115:60", "ramp:-85:-118:150"]
SEEDS = (1, 2, 3)


def adapt_cost(d):
    if d is None:
        return 1e3
    att95 = d["att_age_p95"] if d["att_age_p95"] >= 0 else 5000
    sent = max(1, d["cmd_sent"])
    return (min(att95, 20000) / 100 + 40 * d["cmd_lost"] / sent + 20 * min(d["max_down_gap"], 10)
            + 5 * d["resyncs"] + 0.2 * d["switches"])


def evaluate(modes, p, cap="light"):
    jobs = []
    for sc in SCENS:
        for s in SEEDS:
            a = ["--cap", f"{sweep.CAPS}/{cap}.bin", "--work", "mixed:240", "--scen", sc, "--seed", str(s), "--intf", "2:2000",
                 "--adapt", f"{p['down']}:{p['up']}:{p['loss']}:{p['win']}:{p['hold']}:{p['ann']}"]
            for m in modes:
                a += ["--mode", m]
            jobs.append(a)
    rows = sweep.run_many(jobs)
    return sum(adapt_cost(d) for d in rows) / len(rows), rows


STEPS = {"down": [1, 2, 3, 4, 6, 8], "up": [4, 6, 8, 10, 12, 15], "loss": [0.1, 0.15, 0.25, 0.35, 0.5],
         "win": [8, 12, 25, 40, 60], "hold": [10, 20, 40, 80, 150], "ann": [2, 4, 6, 10]}

if __name__ == "__main__":
    sweep.snapshot()
    lad = json.load(open(sys.argv[1]))
    modes = lad["ladders"][sys.argv[2]]["modes"]
    rounds = int(sys.argv[3]) if len(sys.argv) > 3 else 2
    p = {"down": 3, "up": 9, "loss": 0.25, "win": 25, "hold": 40, "ann": 4}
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
