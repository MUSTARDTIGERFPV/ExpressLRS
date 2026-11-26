#!/usr/bin/env python3
"""MAVLink FTP bulk download over the link: measures real payload throughput.

Reads a file from the vehicle with BurstReadFile, re-requesting whatever is missing,
then checks it byte for byte against a local copy (if given).

usage: ftp_bulk.py [--link tcp:127.0.0.1:5820] [--path ftp256k.bin] [--ref FILE] [--label X]
Prints one JSON line: bytes, seconds, kbit/s, bursts, re-requests, naks, match.
"""
import argparse, json, struct, sys, time
from pymavlink import mavutil

OP_TERMINATE, OP_RESET, OP_OPEN_RO, OP_READ, OP_BURST = 1, 2, 4, 5, 15
OP_ACK, OP_NAK = 128, 129
DATA_MAX = 239


def pack(seq, session, op, size=0, offset=0, data=b"", req_op=0, burst_complete=0):
    hdr = struct.pack("<HBBBBBxI", seq, session, op, size, req_op, burst_complete, offset)
    p = hdr + data
    return list(p + bytes(251 - len(p)))


def unpack(payload):
    b = bytes(payload)
    seq, session, op, size, req_op, bc, offset = struct.unpack("<HBBBBBxI", b[:12])
    return seq, session, op, size, req_op, bc, offset, b[12:12 + size]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--link", default="tcp:127.0.0.1:5820")
    ap.add_argument("--path", default="ftp256k.bin")
    ap.add_argument("--ref")
    ap.add_argument("--label", default="ftp")
    ap.add_argument("--timeout", type=float, default=300)
    ap.add_argument("--debug", action="store_true")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.link, source_system=255, source_component=190)
    t0 = time.time()
    while time.time() - t0 < 60:
        m.mav.heartbeat_send(6, 8, 0, 0, 0)
        if m.recv_match(type="HEARTBEAT", blocking=True, timeout=1) and m.target_system:
            break
    tsys, tcomp = m.target_system or 1, 1
    seq = [0]

    def send(op, **kw):
        seq[0] = (seq[0] + 1) & 0xFFFF
        m.mav.file_transfer_protocol_send(0, tsys, tcomp, pack(seq[0], kw.pop("session", 0), op, **kw))

    def wait_reply(want_req, tmo=3.0):
        end = time.time() + tmo
        while time.time() < end:
            r = m.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=0.5)
            if r is None:
                continue
            u = unpack(r.payload)
            if u[4] == want_req and u[2] in (OP_ACK, OP_NAK):
                return u
        return None

    # reset sessions, open
    send(OP_RESET); wait_reply(OP_RESET, 2)
    name = a.path.encode() + b"\0"
    r = None
    for _ in range(5):
        send(OP_OPEN_RO, size=len(name), data=name)
        r = wait_reply(OP_OPEN_RO, 4)
        if r:
            break
    if not r or r[2] != OP_ACK:
        print(json.dumps({"label": a.label, "error": f"open failed {r}"})); return 1
    session = r[1]
    fsize = struct.unpack("<I", r[7][:4])[0]
    reopens = [0]

    def reopen():
        # ArduPilot drops the file after an EOF or a failed burst: open it again and carry on from the holes
        for _ in range(5):
            send(OP_OPEN_RO, size=len(name), data=name)
            rr = wait_reply(OP_OPEN_RO, 3)
            if rr and rr[2] == OP_ACK:
                reopens[0] += 1
                return rr[1]
            send(OP_RESET); wait_reply(OP_RESET, 1)
        return None

    got = {}          # offset -> bytes
    have = 0
    bursts = rereq = naks = 0
    nakc = {}; gaps = []
    dbg = (lambda x: print(x, file=sys.stderr)) if a.debug else (lambda x: None)
    t_start = time.time()
    last_rx = time.time()

    holes_sent = {}   # offset -> time a single-packet read was sent (hole fill)
    reads = 0
    bursting = True
    max_end = 0

    def holes():
        return [o for o in range(0, fsize, DATA_MAX) if o not in got]

    # one burst to EOF (ArduPilot sends up to 2000 packets per burst); a new burst only if it ends early. Whatever
    # the link lost is then filled with single-packet reads, a few in flight, so nothing is sent twice on purpose.
    send(OP_BURST, session=session, offset=0, size=DATA_MAX); bursts += 1
    while have < fsize and time.time() - t_start < a.timeout:
        r = m.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=0.05)
        now = time.time()
        if r is not None:
            _, s, op, size, req, bc, off, data = unpack(r.payload)
            if req in (OP_BURST, OP_READ) and op == OP_ACK and s == session:
                gap = now - last_rx
                if gap > 0.3: gaps.append((round(now - t_start, 2), round(gap, 2), off))
                last_rx = now
                if off not in got and size:
                    got[off] = data; have += size
                max_end = max(max_end, off + size)
                holes_sent.pop(off, None)
                if req == OP_BURST and bc:
                    if max_end < fsize:
                        send(OP_BURST, session=session, offset=max_end, size=DATA_MAX); bursts += 1
                    else:
                        bursting = False
            elif op == OP_NAK and req in (OP_BURST, OP_READ):
                naks += 1; last_rx = now
                code = data[0] if data else -1
                nakc[code] = nakc.get(code, 0) + 1
                if naks <= 5: dbg(f"NAK code={list(data[:2])} req={req} off={off} have={have}")
                if code in (4, 10):
                    session = reopen()
                    if session is None:
                        break
                    holes_sent.clear()
                if req == OP_BURST:
                    if code == 6 or max_end >= fsize:
                        bursting = False
                    else:
                        send(OP_BURST, session=session, offset=max_end, size=DATA_MAX); bursts += 1
        if bursting and now - last_rx > 2.0:   # burst stalled (its end was lost): carry on from the highest offset
            if max_end >= fsize:
                bursting = False
            else:
                send(OP_BURST, session=session, offset=max_end, size=DATA_MAX); bursts += 1; rereq += 1
                last_rx = now
        if not bursting:
            for o, ts in list(holes_sent.items()):
                if now - ts > 2.0:
                    del holes_sent[o]; rereq += 1
            for o in holes():
                if len(holes_sent) >= 4:
                    break
                if o not in holes_sent:
                    send(OP_READ, session=session, offset=o, size=DATA_MAX); reads += 1
                    holes_sent[o] = now
    dt = time.time() - t_start
    send(OP_TERMINATE, session=session); wait_reply(OP_TERMINATE, 1)

    blob = bytearray(fsize)
    for off, d in got.items():
        blob[off:off + len(d)] = d
    match = None
    if a.ref:
        ref = open(a.ref, "rb").read()
        match = bytes(blob) == ref
    res = {"label": a.label, "bytes": have, "size": fsize, "s": round(dt, 2),
           "kbit_s": round(have * 8 / dt / 1000, 1), "bursts": bursts, "reads": reads, "rereq": rereq,
           "naks": naks, "reopens": reopens[0], "nak_codes": nakc, "gaps_gt300ms": len(gaps), "gap_s": round(sum(g[1] for g in gaps), 1), "match": match, "complete": have >= fsize}
    print(json.dumps(res))
    dbg(f"gaps (t, gap, off): {gaps[:30]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
