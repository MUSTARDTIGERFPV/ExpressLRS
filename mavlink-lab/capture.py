#!/usr/bin/env python3
"""Capture the raw byte stream ArduPilot SITL emits on a telemetry port.

SERIAL0 (truth/control port) sets the stream rates of the captured port, then the
captured port's bytes are logged with arrival timestamps:  <f64 t><u32 n><n bytes> records.

usage: capture.py --profile mp --seconds 60 --out captures/mp.bin [--params] [--mission]
"""
import argparse, socket, struct, threading, time
from pymavlink import mavutil

PROFILES = {
    # Mission Planner-ish with a fast HUD
    "mp":    dict(RAW_SENS=2, EXT_STAT=2, RC_CHAN=2, POSITION=3, EXTRA1=10, EXTRA2=10, EXTRA3=3, ADSB=0, PARAMS=10),
    # light long-range setup
    "light": dict(RAW_SENS=1, EXT_STAT=1, RC_CHAN=1, POSITION=2, EXTRA1=4, EXTRA2=4, EXTRA3=1, ADSB=0, PARAMS=10),
    # greedy GCS
    "heavy": dict(RAW_SENS=10, EXT_STAT=5, RC_CHAN=5, POSITION=10, EXTRA1=20, EXTRA2=20, EXTRA3=5, ADSB=0, PARAMS=10),
}


STREAM_IDS = {1: "RAW_SENS", 2: "EXT_STAT", 3: "RC_CHAN", 6: "POSITION", 10: "EXTRA1", 11: "EXTRA2", 12: "EXTRA3"}


def set_rates(ctl, port_idx, prof):
    for k, v in prof.items():
        name = f"MAV{port_idx}_{k}"  # ArduPilot 4.7 renamed SRn_* to MAVn_*
        ctl.mav.param_set_send(ctl.target_system, ctl.target_component, name.encode(), float(v),
                               mavutil.mavlink.MAV_PARAM_TYPE_INT16)
        time.sleep(0.05)


def fly(ctl):
    """GUIDED takeoff to 40 m, then CIRCLE (60 m radius) so attitude/position keep changing. No-op if already up."""
    hb = ctl.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
    if hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
        return
    ctl.mav.param_set_send(1, 1, b"CIRCLE_RADIUS", 6000, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    ctl.mav.param_set_send(1, 1, b"CIRCLE_RATE", 10, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    for _ in range(60):
        ctl.set_mode("GUIDED")
        ctl.arducopter_arm()
        time.sleep(1)
        hb = ctl.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
        if hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            break
    ctl.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 40)
    time.sleep(20)
    ctl.set_mode("CIRCLE")
    time.sleep(5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--ctl-port", type=int, default=5800)
    ap.add_argument("--cap-port", type=int, default=5802)
    ap.add_argument("--port-idx", type=int, default=2)
    ap.add_argument("--profile", default="mp")
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--params", action="store_true", help="request full param list over the captured port")
    ap.add_argument("--fly", action="store_true", help="take off and circle first (data changes like in flight)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()

    ctl = mavutil.mavlink_connection(f"tcp:{a.host}:{a.ctl_port}", source_system=250)
    ctl.wait_heartbeat(timeout=30)
    set_rates(ctl, a.port_idx, PROFILES[a.profile])
    if a.fly:
        fly(ctl)

    s = socket.create_connection((a.host, a.cap_port))
    # a GCS on the captured port: heartbeat at 1 Hz so AP keeps streaming to it
    gcs = mavutil.mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
    stop = threading.Event()

    def hb():
        while not stop.is_set():
            s.sendall(gcs.heartbeat_encode(6, 8, 0, 0, 0).pack(gcs))
            time.sleep(1)
    threading.Thread(target=hb, daemon=True).start()
    # like Mission Planner: ask for the stream groups on this link (AP applies MAVn_* params only at boot)
    for sid, key in STREAM_IDS.items():
        s.sendall(gcs.request_data_stream_encode(1, 1, sid, PROFILES[a.profile][key], 1).pack(gcs))
    if a.params:
        time.sleep(2)
        s.sendall(gcs.param_request_list_encode(1, 1).pack(gcs))

    t0 = time.time()
    with open(a.out, "wb") as f:
        while time.time() - t0 < a.seconds:
            d = s.recv(4096)
            if not d:
                break
            f.write(struct.pack("<dI", time.time() - t0, len(d)) + d)
    stop.set()
    print("done", a.out)


if __name__ == "__main__":
    main()
