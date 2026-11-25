#!/usr/bin/env python3
"""MAVLink link scorecard. Acts as the GCS at the ground end of a link under test.

  truth port : SITL SERIAL0 (direct, lossless) - FC clock for message age, nothing else
  link port  : the ground end of the link (linkemu tcp, or the hardware bridge)
  ctl        : optional UDP loss control of linkemu ("loss up 0.2" ...)

Phases (each optional): telemetry soak, command RTT, param download, mission upload.
Prints one JSON line per run.
usage: harness.py --link tcp:127.0.0.1:5810 --loss 0.0 0.1 0.3 --phases tel,cmd,param,mission
"""
import argparse, json, socket, threading, time
from collections import defaultdict
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

PROFILES = {
    "mp":    {1: 2, 2: 2, 3: 2, 6: 3, 10: 10, 11: 10, 12: 3},  # Mission Planner-like, ~4 kB/s raw
    "light": {1: 1, 2: 1, 3: 1, 6: 2, 10: 4, 11: 4, 12: 1},    # careful long-range setup, ~1.7 kB/s raw
    "min":   {1: 0, 2: 1, 3: 1, 6: 1, 10: 2, 11: 2, 12: 1},    # bare minimum, ~0.8 kB/s raw
}
STREAMS = PROFILES["mp"]
TIMED = {"ATTITUDE", "GLOBAL_POSITION_INT", "VFR_HUD", "SYS_STATUS", "AHRS2", "SIMSTATE", "LOCAL_POSITION_NED",
         "RAW_IMU", "SCALED_PRESSURE", "NAV_CONTROLLER_OUTPUT", "SYSTEM_TIME", "RC_CHANNELS", "GPS_RAW_INT"}


class Truth(threading.Thread):
    """tracks the FC's time_boot_ms from the lossless port"""
    def __init__(self, url):
        super().__init__(daemon=True)
        self.c = mavutil.mavlink_connection(url, source_system=250)
        self.boot_ms = 0
        self.at = time.time()

    def now_boot_ms(self):
        return self.boot_ms + (time.time() - self.at) * 1000

    def run(self):
        self.c.mav.request_data_stream_send(1, 1, 10, 50, 1)  # ATTITUDE 50 Hz on the truth port
        while True:
            m = self.c.recv_match(type="ATTITUDE", blocking=True, timeout=1)
            if m:
                self.boot_ms, self.at = m.time_boot_ms, time.time()


class Gcs(threading.Thread):
    def __init__(self, url, truth):
        super().__init__(daemon=True)
        self.c = mavutil.mavlink_connection(url, source_system=255, source_component=190, robust_parsing=True)
        self.truth = truth
        self.lock = threading.Lock()
        self.reset()
        self.handlers = []
        self.hist = __import__("collections").deque(maxlen=4000)
        self.consumed = set()

    def reset(self):
        self.count = defaultdict(int)
        self.ages = defaultdict(list)
        self.hb_times = []
        self.bad = 0
        self.t0 = time.time()

    def run(self):
        last_hb = 0
        while True:
            now = time.time()
            if now - last_hb > 1:
                self.c.mav.heartbeat_send(6, 8, 0, 0, 0)
                last_hb = now
            m = self.c.recv_msg()
            if m is None:
                time.sleep(0.002)
                continue
            t = m.get_type()
            with self.lock:
                if t == "BAD_DATA":
                    self.bad += 1
                    continue
                self.count[t] += 1
                if t == "HEARTBEAT" and m.get_srcSystem() == 1:
                    self.hb_times.append(now)
                if t in TIMED and hasattr(m, "time_boot_ms") and self.truth.boot_ms:
                    self.ages[t].append(self.truth.now_boot_ms() - m.time_boot_ms)
            with self.lock:
                self.hist.append((now, m))
            for h in list(self.handlers):
                h(m)

    def wait_for(self, pred, timeout, since=None):
        """first message matching pred received at/after `since` (default: now). Race-free: scans the history too."""
        since = time.time() if since is None else since
        end = time.time() + timeout
        while True:
            with self.lock:
                for t, m in self.hist:
                    if t >= since and id(m) not in self.consumed and pred(m):
                        self.consumed.add(id(m))
                        return m
            if time.time() >= end:
                return None
            time.sleep(0.003)


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(len(v) * p))] if v else None


def phase_tel(g, secs):
    for sid, hz in STREAMS.items():
        g.c.mav.request_data_stream_send(1, 1, sid, hz, 1)
    time.sleep(3)
    with g.lock:
        g.reset()
    time.sleep(secs)
    with g.lock:
        dur = time.time() - g.t0
        hb = g.hb_times
        gaps = [b - a for a, b in zip(hb, hb[1:])] or [dur]
        ages = [a for v in g.ages.values() for a in v]
        r = {"msgs_per_s": round(sum(g.count.values()) / dur, 1),
             "att_hz": round(g.count["ATTITUDE"] / dur, 1), "gpi_hz": round(g.count["GLOBAL_POSITION_INT"] / dur, 1),
             "sys_status_hz": round(g.count["SYS_STATUS"] / dur, 2), "hb_max_gap_s": round(max(gaps), 2),
             "age_p50_ms": round(pct(ages, .5) or -1), "age_p95_ms": round(pct(ages, .95) or -1),
             "bad_data": g.bad, "types": len(g.count)}
    return r


def phase_cmd(g, n=20):
    rtts, lost = [], 0
    for i in range(n):
        t = time.time()
        g.c.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, 242, 0, 0, 0, 0, 0, 0)  # HOME_POSITION
        m = g.wait_for(lambda m: m.get_type() == "COMMAND_ACK" and m.command == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 3, since=t)
        if m:
            rtts.append((time.time() - t) * 1000)
        else:
            lost += 1
        time.sleep(0.2)
    return {"cmd_rtt_p50_ms": round(pct(rtts, .5) or -1), "cmd_rtt_p95_ms": round(pct(rtts, .95) or -1), "cmd_lost": lost}


def phase_param(g, timeout=90):
    got, total = {}, [None]

    def h(m):
        if m.get_type() == "PARAM_VALUE":
            total[0] = m.param_count
            got[m.param_index] = 1
    g.handlers.append(h)
    t0 = time.time()
    g.c.mav.param_request_list_send(1, 1)
    last_progress, last_n = time.time(), 0
    while time.time() - t0 < timeout:
        time.sleep(0.25)
        if total[0] and len(got) >= total[0]:
            break
        if len(got) != last_n:
            last_n, last_progress = len(got), time.time()
        elif total[0] and time.time() - last_progress > 1.5:  # stalled: re-request missing, like MP does
            for idx in [i for i in range(total[0]) if i not in got][:20]:
                g.c.mav.param_request_read_send(1, 1, b"", idx)
            last_progress = time.time()
    g.handlers.remove(h)
    dt = time.time() - t0
    return {"param_s": round(dt, 1), "param_got": len(got), "param_total": total[0]}


def phase_mission(g, n=100, timeout=60):
    """upload n waypoints like a GCS: answer each MISSION_REQUEST(_INT); INVALID_SEQUENCE acks are not final"""
    t0 = time.time()
    g.c.mav.mission_count_send(1, 1, n, 0)
    since, sent, bad_acks, last_req = t0, 0, 0, t0
    while time.time() - t0 < timeout:
        m = g.wait_for(lambda m: m.get_type() in ("MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"), 2, since=since)
        if m is None:
            if sent == 0:
                g.c.mav.mission_count_send(1, 1, n, 0)
            continue
        if m.get_type() == "MISSION_ACK":
            if m.type == 13:  # MAV_MISSION_INVALID_SEQUENCE: a duplicate item crossed a retry, keep going
                bad_acks += 1
                continue
            return {"mission_s": round(time.time() - t0, 1), "mission_ok": m.type == 0, "mission_ack": m.type,
                    "mission_items": n, "mission_seq_errs": bad_acks, "mission_sent": sent}
        s = m.seq
        g.c.mav.mission_item_int_send(1, 1, s, 3, 16, 0, 1, 0, 0, 0, 0, int(-353632610 + s * 1000), int(1491652300 + s * 1000), 50, 0)
        sent += 1
    return {"mission_s": round(time.time() - t0, 1), "mission_ok": False, "mission_ack": -1, "mission_items": n,
            "mission_seq_errs": bad_acks, "mission_sent": sent}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--truth", default="tcp:127.0.0.1:5800")
    ap.add_argument("--link", default="tcp:127.0.0.1:5810")
    ap.add_argument("--ctl", default="127.0.0.1:5811")
    ap.add_argument("--loss", nargs="*", type=float, default=[0.0])
    ap.add_argument("--burst", default="", help="pGB,pBG,lossBad applied both ways instead of --loss")
    ap.add_argument("--tel-secs", type=float, default=30)
    ap.add_argument("--phases", default="tel,cmd,param,mission")
    ap.add_argument("--label", default="")
    ap.add_argument("--profile", default="mp")
    a = ap.parse_args()
    global STREAMS
    STREAMS = PROFILES[a.profile]
    truth = Truth(a.truth)
    truth.start()
    g = Gcs(a.link, truth)
    g.start()
    ch, cp = a.ctl.split(":")
    ctl = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    phases = a.phases.split(",")
    time.sleep(3)
    for loss in a.loss:
        if a.burst:
            gb, bg, lb = a.burst.split(",")
            for d in ("up", "down"):
                ctl.sendto(f"burst {d} {gb} {bg} {lb}".encode(), (ch, int(cp)))
        else:
            for d in ("up", "down"):
                ctl.sendto(f"loss {d} {loss}".encode(), (ch, int(cp)))
        time.sleep(1)
        r = {"label": a.label, "profile": a.profile, "loss": loss, "burst": a.burst}
        if "tel" in phases:
            r.update(phase_tel(g, a.tel_secs))
        if "cmd" in phases:
            r.update(phase_cmd(g))
        if "param" in phases:
            r.update(phase_param(g))
        if "mission" in phases:
            r.update(phase_mission(g))
        print(json.dumps(r), flush=True)


if __name__ == "__main__":
    main()
