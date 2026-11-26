#!/usr/bin/env python3
"""Cold start to full parameter list: start the bridge (opening the ports resets both boards), then act like a GCS:
heartbeats out, wait for the FC's first heartbeat over the link, request the parameter list, and re-request what is
missing (by index) when the stream stalls, the way Mission Planner does.

usage: param_after.py TXCOM RXCOM [--reps N] [--label X]
One JSON line per run: t_hb (s from bridge start to the first FC heartbeat), t_params (to the last parameter),
params (count), rereq (single-parameter re-requests).
"""
import argparse, json, os, subprocess, sys, time
from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))


def one(a, rep):
    log = os.path.join(HERE, "bridge.log")
    open(log, "w").close()
    br = subprocess.Popen([sys.executable, os.path.join(HERE, "bridge.py"), "--air", a.rx, "--sitl", "127.0.0.1:5802",
                           "--ground", a.tx, "--listen", "5820", "--log", log],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    try:
        m = None
        while m is None and time.time() - t0 < 10:
            try:
                m = mavutil.mavlink_connection("tcp:127.0.0.1:5820", source_system=255, source_component=190)
            except OSError:
                time.sleep(0.2)
        res = {"label": a.label, "rep": rep}
        t_hb = None
        last_hb_out = 0
        while time.time() - t0 < a.timeout:
            if time.time() - last_hb_out > 0.5:
                m.mav.heartbeat_send(6, 8, 0, 0, 0); last_hb_out = time.time()
            r = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.1)
            if r and r.get_srcSystem() == 1 and r.get_srcComponent() == 1:
                t_hb = time.time(); break
        if t_hb is None:
            res["error"] = "no heartbeat"; return res
        res["t_hb"] = round(t_hb - t0, 1)
        got, total, rereq = {}, None, 0
        m.mav.param_request_list_send(1, 1)
        last_rx = time.time()
        while time.time() - t0 < a.timeout:
            if time.time() - last_hb_out > 0.5:
                m.mav.heartbeat_send(6, 8, 0, 0, 0); last_hb_out = time.time()
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.1)
            if r:
                total = r.param_count
                if r.param_index < 65535:
                    got[r.param_index] = 1
                last_rx = time.time()
                if total and len(got) >= total:
                    break
            elif time.time() - last_rx > 1.0:
                if total is None:
                    m.mav.param_request_list_send(1, 1); rereq += 1
                else:
                    for i in [i for i in range(total) if i not in got][:10]:
                        m.mav.param_request_read_send(1, 1, b"", i); rereq += 1
                last_rx = time.time()
        res.update({"t_params": round(time.time() - t0, 1), "params": len(got), "total": total, "rereq": rereq})
        return res
    finally:
        br.terminate()
        try:
            br.wait(3)
        except Exception:
            br.kill()
        time.sleep(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tx"); ap.add_argument("rx")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--label", default="cold")
    ap.add_argument("--timeout", type=float, default=90)
    a = ap.parse_args()
    for rep in range(a.reps):
        print(json.dumps(one(a, rep)), flush=True)


if __name__ == "__main__":
    main()
