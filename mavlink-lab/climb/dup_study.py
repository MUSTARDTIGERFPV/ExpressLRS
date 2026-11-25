#!/usr/bin/env python3
"""Spare-room duplicates of unacked reliable segments (--dup 1) vs none, CR 4/7 on every rung, physics PHY.
Reports mean cost and the reliable-traffic metrics it targets (command RTT p95, param and mission times).
usage: dup_study.py [impl_dB]"""
import sys
import sweep

RUNGS = [("M20", 5, 812500, 20000, -107), ("M60", 6, 406250, 60000, -112), ("M100", 7, 406250, 100000, -114),
         ("M150", 8, 406250, 150000, -117)]
CHANNELS = [("+8dB", 8, "0:2000"), ("+4dB", 4, "0:2000"), ("+8dB intf10/s", 8, "10:3000")]
SEEDS = [1, 2, 3, 4]


def main():
    impl = sys.argv[1] if len(sys.argv) > 1 else "5"
    sweep.snapshot()
    jobs, keys = [], []
    for name, sf, bw, fr, sens in RUNGS:
        m = sweep.mode_str(sf, bw, 3, fr, 128)
        for cl, rel, intf in CHANNELS:
            for dup in (0, 1):
                for seed in SEEDS:
                    jobs.append(["--cap", sweep.CAPS + "/mp.bin", "--mode", m, "--scen", f"static:{sens + rel}", "--phy", "ber",
                                 "--impl", impl, "--seed", str(seed), "--work", "mixed:240", "--intf", intf, "--dup", str(dup)])
                    keys.append((name, cl, dup))
    rows = sweep.run_many(jobs, workers=12)
    agg = {}
    for k, r in zip(keys, rows):
        agg.setdefault(k, []).append(r)
    mean = lambda v: sum(v) / len(v) if v else float("nan")
    print(f"{'rung':5s} {'channel':14s} dup  cost   rtt_p95  param_s  mission_s  cmd_lost")
    for name, *_ in RUNGS:
        for cl, *_ in CHANNELS:
            for dup in (0, 1):
                rs = agg[(name, cl, dup)]
                ok = [r for r in rs if r]
                print(f"{name:5s} {cl:14s} {dup}  {mean([sweep.cost(r) for r in rs]):6.1f} {mean([r['rtt_p95'] for r in ok]):8.0f}"
                      f" {mean([r['param_s'] for r in ok]):8.1f} {mean([r['mission_s'] for r in ok]):9.1f} {mean([r['cmd_lost'] for r in ok]):8.2f}")


if __name__ == "__main__":
    main()
