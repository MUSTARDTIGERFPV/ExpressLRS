#!/usr/bin/env python3
"""Pick an MLINK rate ladder from grid results.

1. candidates: the best few modes per signal level from each grid file (packets <= MAXPKT)
2. re-score every candidate at every level (4 seeds x mp+light, firmware-realistic timing)
3. choose K modes minimising sum over levels of the best cost within the set (exhaustive for small K)

usage: ladder.py OUT.json grid1.jsonl [grid2.jsonl ...]
"""
import itertools, json, sys, collections
import sweep

LEVELS = [-85, -95, -100, -104, -107, -110, -113, -116, -119, -122]
MAXPKT = 128
PER_LEVEL = 4


def candidates(paths):
    cands = set()
    for p in paths:
        by = collections.defaultdict(list)
        for line in open(p):
            d = json.loads(line)
            m, lv = d["label"].rsplit("|", 1)
            kv = dict(x.split("=") for x in m.split(","))
            if int(kv["maxpkt"]) > MAXPKT:
                continue
            by[int(lv)].append((d["cost"], m))
        for lv, lst in by.items():
            for c, m in sorted(lst)[:PER_LEVEL]:
                cands.add(m)
    return sorted(cands)


def score_matrix(cands):
    jobs, keys = [], []
    for m in cands:
        for lv in LEVELS:
            for cap in ("mp", "light"):
                for s in (1, 2):
                    jobs.append(["--cap", f"{sweep.CAPS}/{cap}.bin", "--mode", m, "--scen", f"static:{lv}", "--seed", str(s),
                                 "--intf", "2:2000"])
                    keys.append((m, lv))
    rows = sweep.run_many(jobs)
    acc = collections.defaultdict(list)
    for k, d in zip(keys, rows):
        acc[k].append(sweep.cost(d))
    return {k: sum(v) / len(v) for k, v in acc.items()}


def best_set(cands, M, K):
    best = None
    pool = cands
    if len(pool) > 40:  # prune: keep modes that are within 15% of the best at some level
        keep = set()
        for lv in LEVELS:
            b = min(M[(m, lv)] for m in pool)
            keep |= {m for m in pool if M[(m, lv)] <= b * 1.15}
        pool = sorted(keep)
    for combo in itertools.combinations(pool, K):
        tot = sum(min(M[(m, lv)] for m in combo) for lv in LEVELS)
        if best is None or tot < best[0]:
            best = (tot, combo)
    return best, pool


if __name__ == "__main__":
    sweep.snapshot()
    out, paths = sys.argv[1], sys.argv[2:]
    cands = candidates(paths)
    print(f"{len(cands)} candidates", file=sys.stderr)
    M = score_matrix(cands)
    res = {"levels": LEVELS, "matrix": {f"{m}|{lv}": c for (m, lv), c in M.items()}, "ladders": {}}
    envelope = sum(min(M[(m, lv)] for m in cands) for lv in LEVELS)
    print(f"envelope (all candidates) total {envelope:.1f}")
    for K in (2, 3, 4, 5):
        (tot, combo), pool = best_set(cands, M, K)
        # order fastest (best at strong signal) to most robust
        combo = sorted(combo, key=lambda m: min(range(len(LEVELS)), key=lambda i: M[(m, LEVELS[i])]))
        res["ladders"][K] = {"total": tot, "modes": combo}
        print(f"K={K} total {tot:.1f} (pool {len(pool)})")
        for m in combo:
            print("   ", m, " ".join(f"{M[(m, lv)]:5.1f}" for lv in LEVELS))
    json.dump(res, open(out, "w"), indent=1)
