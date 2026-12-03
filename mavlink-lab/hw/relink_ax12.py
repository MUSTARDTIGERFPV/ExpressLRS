#!/usr/bin/env python3
"""Reconnect timing with the AX12 as TX: reboot its ELRS module through the hub, time the RX's way back.

  relink_ax12.py LOG [--reps N] [--hub 5779] [--label X]
LOG is the bridge log of the RX (its 1 Hz '#RX' bench lines). For each rep: wait until the RX is connected on M20,
reboot the TX, then report when the RX lost the link, got it back (cs=0) and was back on M20 (rate=10), in seconds
from the reboot (+-1 s, the bench lines are 1 Hz). One JSON line per rep.
"""
import argparse, json, re, socket, time

LINE = re.compile(rb"^([\d.]+) air #RX t=\d+ cs=(\d+) rate=(\d+)")


def tail_state(path, since):
    """(cs, rate, t) of the newest #RX line written after 'since' (wall time), or None"""
    with open(path, "rb") as f:
        f.seek(0, 2)
        f.seek(max(0, f.tell() - 20000))
        last = None
        for ln in f.read().splitlines():
            m = LINE.match(ln)
            if m and float(m.group(1)) > since:
                last = (int(m.group(2)), int(m.group(3)), float(m.group(1)))
        return last


def hub_reboot(port):
    s = socket.create_connection(("127.0.0.1", port), timeout=3)
    s.sendall((json.dumps({"id": 1, "op": "mcu.rebootElrs"}) + "\n").encode())
    s.settimeout(5)
    try:
        s.recv(4096)
    except socket.timeout:
        pass
    s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--reps", type=int, default=5)
    ap.add_argument("--hub", type=int, default=5779)
    ap.add_argument("--label", default="")
    a = ap.parse_args()
    for rep in range(a.reps):
        t = time.time()
        while True:  # settled: connected on M20
            st = tail_state(a.log, time.time() - 1.5)
            if st and st[0] == 0 and st[1] == 10:
                break
            if time.time() - t > 90:
                print(json.dumps({"label": a.label, "rep": rep, "fail": "never settled"}), flush=True)
                return
            time.sleep(0.3)
        time.sleep(2)
        t0 = time.time()
        hub_reboot(a.hub)
        lost = up = m20 = None
        while time.time() - t0 < 90:
            st = tail_state(a.log, t0)
            if st:
                cs, rate, ts = st
                if lost is None and cs != 0:
                    lost = round(ts - t0, 1)
                elif lost is not None and up is None and cs == 0:
                    up = round(ts - t0, 1)
                if up is not None and cs == 0 and rate == 10:
                    m20 = round(ts - t0, 1)
                    break
            time.sleep(0.3)
        print(json.dumps({"label": a.label, "rep": rep, "lost": lost, "up": up, "m20": m20}), flush=True)


if __name__ == "__main__":
    main()
