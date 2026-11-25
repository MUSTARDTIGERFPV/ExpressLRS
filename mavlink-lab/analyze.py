#!/usr/bin/env python3
"""Traffic study on a SITL capture: what does each MAVLink-encoding idea actually save?

Reports offered load per message type and the encoded size under:
  raw       MAVLink v2 as emitted
  hdr       compact header (msgid code + len, sysid/compid pair code), link CRC replaces MAVLink CRC
  hdr+x4    hdr + mLRS mavlinkX "X4" payload bit-code (zeros/255/RLE), cost computed exactly
  hdr+dx4   hdr + XOR delta against the previous payload of the same (sys,comp,msgid), then X4
usage: analyze.py captures/mp.bin [...]
"""
import struct, sys
from collections import Counter, defaultdict
from pymavlink.dialects.v20 import ardupilotmega as m

# one-shot / transactional messages: must be delivered reliably and in order
RELIABLE = {"PARAM_VALUE", "PARAM_SET", "STATUSTEXT", "COMMAND_ACK", "COMMAND_LONG", "COMMAND_INT",
            "MISSION_ITEM_INT", "MISSION_REQUEST_INT", "MISSION_COUNT", "MISSION_ACK", "MISSION_REQUEST",
            "MISSION_CURRENT", "FILE_TRANSFER_PROTOCOL", "HOME_POSITION", "GPS_GLOBAL_ORIGIN",
            "AUTOPILOT_VERSION", "PARAM_REQUEST_LIST", "PARAM_REQUEST_READ", "TIMESYNC",
            "MISSION_ITEM_REACHED", "LOG_ENTRY", "LOG_DATA"}


def frames(path):
    raw = open(path, "rb").read()
    p = m.MAVLink(None)
    p.robust_parsing = True
    i = 0
    while i < len(raw):
        t, n = struct.unpack_from("<dI", raw, i)
        i += 12
        for msg in p.parse_buffer(raw[i:i + n]) or []:
            if isinstance(msg, m.MAVLink_bad_data):
                continue
            yield t, msg
        i += n


def x4_bits(payload):
    """exact bit cost of mLRS X4 code for a payload (greedy RLE for runs >= 5)."""
    bits, i, n = 0, 0, len(payload)
    while i < n:
        b = payload[i]
        if b in (0, 255):
            j = i
            while j < n and payload[j] == b and j - i < 255:
                j += 1
            run = j - i
            single = 3 if b == 0 else 4
            if run * single > 13:
                bits += 13
            else:
                bits += run * single
            i = j
            continue
        bits += 8 if (1 <= b <= 64 or 191 <= b <= 254) else 9
        i += 1
    return bits


def hdr_bytes(msg):
    # 1 B message code (top-255 dictionary; rare ids escape +3 B, ignored here), 1 B length,
    # sys/comp pair implied when it is the autopilot (1,1), else 2 B
    hdr = msg.get_header()
    pair = 0 if (hdr.srcSystem, hdr.srcComponent) == (1, 1) else 2
    return 2 + pair


def main():
    for path in sys.argv[1:]:
        per = defaultdict(lambda: Counter())
        prev = {}
        dur = 0
        for t, msg in frames(path):
            dur = t
            buf = msg.get_msgbuf()
            payload = bytes(buf[10:-2])  # v2: 10 B header, 2 B CRC (no signing in SITL)
            name = msg.get_type()
            key = (msg.get_srcSystem(), msg.get_srcComponent(), msg.get_msgId())
            h = hdr_bytes(msg)
            c = per[name]
            c["n"] += 1
            c["raw"] += len(buf)
            c["hdr"] += h + len(payload)
            c["x4"] += h + (x4_bits(payload) + 7) // 8
            old = prev.get(key)
            if old is not None and name not in RELIABLE:
                L = max(len(old), len(payload))
                a, b = old.ljust(L, b"\0"), payload.ljust(L, b"\0")
                d = bytes(x ^ y for x, y in zip(a, b))
                c["dx4"] += h + 1 + (x4_bits(d.rstrip(b"\0")) + 7) // 8
            else:
                c["dx4"] += h + (x4_bits(payload) + 7) // 8
            prev[key] = payload
        tot = Counter()
        for c in per.values():
            tot.update(c)
        rel = Counter()
        for k, c in per.items():
            if k in RELIABLE:
                rel.update(c)
        print(f"\n== {path}  {dur:.0f}s  {tot['n']/dur:.0f} msg/s")
        print(f"{'msg':28s} {'Hz':>6s} {'B/s raw':>8s} {'hdr':>6s} {'x4':>6s} {'dx4':>6s}")
        for k, c in sorted(per.items(), key=lambda kv: -kv[1]["raw"])[:22]:
            print(f"{k:28s} {c['n']/dur:6.1f} {c['raw']/dur:8.0f} {c['hdr']/dur:6.0f} {c['x4']/dur:6.0f} {c['dx4']/dur:6.0f}")
        for label, c in (("TOTAL", tot), ("  of which reliable", rel)):
            print(f"{label:28s} {c['n']/dur:6.1f} {c['raw']/dur:8.0f} {c['hdr']/dur:6.0f} {c['x4']/dur:6.0f} {c['dx4']/dur:6.0f}")
        r = tot["raw"]
        print(f"ratio vs raw: hdr {tot['hdr']/r:.2f}  hdr+x4 {tot['x4']/r:.2f}  hdr+dx4 {tot['dx4']/r:.2f}")


if __name__ == "__main__":
    main()
