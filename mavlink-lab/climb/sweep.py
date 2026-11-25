#!/usr/bin/env python3
"""Parallel mlsim runner + scoring for MLINK hill climbing.

Library use:
    from sweep import run_many, cost
    rows = run_many([["--mode", "sf=6,...", "--scen", "static:-100"], ...])
CLI (single-mode PHY grid over signal levels):
    sweep.py grid OUT.jsonl
"""
import itertools, json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
MLSIM = os.path.join(HERE, "..", "emu", "mlsim")


def snapshot():
    """Run sweeps from a private copy, so rebuilding mlsim mid-sweep cannot break (or change) a running sweep."""
    global MLSIM
    import shutil, tempfile
    d = tempfile.mkdtemp(prefix="mlsim-")
    dst = os.path.join(d, "mlsim")
    shutil.copy2(MLSIM, dst)
    MLSIM = dst
    return dst
CAPS = os.path.join(HERE, "..", "captures")
LEVELS = [-85, -95, -100, -104, -107, -110, -113, -116]   # uplink received dBm; downlink = this - asym


def run(args, timeout=120):
    try:
        p = subprocess.run([MLSIM] + args, capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return None
    if p.returncode != 0 or not p.stdout.strip():
        return None
    d = json.loads(p.stdout.strip().splitlines()[-1])
    d["args"] = args
    return d


def run_many(arglists, workers=4):
    with ThreadPoolExecutor(workers) as ex:
        return list(ex.map(run, arglists))


def cost(d):
    """User-facing cost of one scorecard (lower is better). ~13 for a healthy strong link."""
    if d is None:
        return 1e3
    att95 = d["att_age_p95"] if d["att_age_p95"] >= 0 else 5000
    pos95 = d["pos_age_p95"] if d["pos_age_p95"] >= 0 else 5000
    frac = min(1.0, d["att_hz"] / d["att_src_hz"]) if d["att_src_hz"] > 0 else 0
    tele = min(att95, 5000) / 100 + min(pos95, 5000) / 200 + 10 * (1 - frac)
    sent = max(1, d["cmd_sent"])
    rtt = d["rtt_p95"] if d["rtt_p95"] >= 0 else 3000
    ctrl = min(rtt, 3000) / 100 + 20 * d["cmd_lost"] / sent
    ps = d["param_s"] if d["param_s"] >= 0 and d["param_got"] == d["param_total"] else 150
    ms = d["mission_s"] if d["mission_ok"] else 60
    bulk = ps / 10 + ms / 5
    return round(tele + ctrl + bulk, 2)


def mode_str(sf, bw, cr, frame, maxpkt, split="var", li=0):
    return f"sf={sf},bw={bw},cr={cr},li={li},frame={frame},maxpkt={maxpkt},split={split}"


def grid(out, cap="mp", seeds=(1,), extra=()):
    sfs = [5, 6, 7, 8, 9]
    bws = [406250, 812500, 1625000]
    crs = [1, 2, 4]
    frames = [16000, 20000, 24000, 30000, 40000, 50000, 60000, 80000, 100000]
    pkts = [48, 66, 96, 128, 180, 255]
    jobs = []
    for sf, bw, cr, fr, pk in itertools.product(sfs, bws, crs, frames, pkts):
        m = mode_str(sf, bw, cr, fr, pk)
        for lv in LEVELS:
            for s in seeds:
                jobs.append(["--cap", f"{CAPS}/{cap}.bin", "--mode", m, "--scen", f"static:{lv}", "--seed", str(s),
                             "--label", f"{m}|{lv}"] + list(extra))
    print(f"{len(jobs)} runs", file=sys.stderr)
    with open(out, "w") as f, ThreadPoolExecutor(4) as ex:
        for i, d in enumerate(ex.map(run, jobs)):
            if d is None:
                continue
            d["cost"] = cost(d)
            f.write(json.dumps(d) + "\n")
            if i % 2000 == 0:
                print(f"{i}/{len(jobs)}", file=sys.stderr, flush=True)


def evaluate(mode_args, extra=(), levels=(-85, -100, -104, -107), seeds=(1, 2, 3, 4), cap="mp", workers=4):
    """Mean cost per level over seeds. mode_args: list like ["--mode", "..."] (several --mode for a ladder)."""
    jobs, keys = [], []
    for lv in levels:
        for s in seeds:
            jobs.append(["--cap", f"{CAPS}/{cap}.bin"] + list(mode_args) + ["--scen", f"static:{lv}" if isinstance(lv, (int, float)) else lv,
                                                                     "--seed", str(s), "--intf", "2:2000"] + list(extra))
            keys.append(lv)
    rows = run_many(jobs, workers)
    out = {}
    for k, d in zip(keys, rows):
        out.setdefault(k, []).append(cost(d))
    return {k: round(sum(v) / len(v), 1) for k, v in out.items()}


def grid_weak(out, cap="light", extra=()):
    jobs = []
    for sf, bw, cr, fr, pk in itertools.product([8, 9, 10, 11, 12], [203125, 406250, 812500], [1, 2, 4],
                                                [100000, 150000, 200000, 300000, 400000], [66, 128, 255]):
        m = mode_str(sf, bw, cr, fr, pk)
        for lv in [-107, -110, -113, -116, -119, -122, -125]:
            jobs.append(["--cap", f"{CAPS}/{cap}.bin", "--mode", m, "--scen", f"static:{lv}", "--seed", "1",
                         "--label", f"{m}|{lv}"] + list(extra))
    print(f"{len(jobs)} runs", file=sys.stderr)
    with open(out, "w") as f, ThreadPoolExecutor(int(os.environ.get("WORKERS", "4"))) as ex:
        for d in ex.map(lambda a: run(a, timeout=600), jobs):
            if d is None:
                continue
            d["cost"] = cost(d)
            f.write(json.dumps(d) + "\n")


if __name__ == "__main__":
    snapshot()
    if sys.argv[1] == "gridweak":
        grid_weak(sys.argv[2], extra=sys.argv[3:])
    elif sys.argv[1] == "grid":
        grid(sys.argv[2], extra=sys.argv[3:])
