#!/usr/bin/env python3
"""Effective MAVLink goodput vs RSSI: ExpressLRS MLINK (frame mode) against mLRS, both on 2.4 GHz SX1280.

MODEL / SIMULATION, not a bench measurement.  Everything is derived from the two code bases:
  MLINK : src/lib/MLINK/mlink_elrs.cpp (frame/grant tables, per-packet CR), mlink.cpp (segments), mlink.h (headers),
          src/src/common.cpp (rate rows 10-13, RXsensitivity), src/src/tx_main.cpp mlinkAutoRate (thresholds)
  mLRS  : Common/setup.h (modes), Common/sx-drivers/sx128x_driver.h (SF/BW/CR/ToA), Common/arq.h (1-bit ARQ),
          Common/frame_types.h (64 B up / 82 B down), Common/thirdparty/mavlinkx.h (compression: 19 Hz only)
PHY: ported from mavlink-lab/emu/mlsim.cpp (--phy ber): SNR -> LoRa symbol error rate (Elshabrawy & Robert) ->
per-block survival; first 8 symbols are one block at 4/8; 4/7 and 4/8 blocks correct one bad symbol.
SNR = RSSI - (-174 + 10 log10 BW + NF 6) - implementation loss (5 dB, i.e. mlsim --impl 5).

usage: python mlrs_compare.py            (writes mlrs_compare.png / .csv next to this file)
"""
import csv
import math
import os
import sys
from collections import Counter

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
NF_DB = 6.0
IMPL_DB = 5.0            # mlsim --impl 5 (default 2 runs ~3 dB optimistic against the table sensitivities)
LI_DEPTH = 8             # mlsim --lidepth default (irrelevant for AWGN, symbol errors are independent)
RSSI = np.arange(-70, -125.5, -1.0)   # dBm, strongest first

FTP_FRAME = 266.0        # MAVLink v2 FILE_TRANSFER_PROTOCOL frame: 10 hdr + 254 payload + 2 crc (bulk traffic model)
FTP_REC = 257.0          # MLINK record for it: code + pair + len (3 B) + 254 payload   (mlink.cpp mlinkEncodeRecord)
FTP_FILE_BYTES = 239.0   # file bytes in one full FTP burst-read message (calibration view only)


# ----------------------------------------------------------------------------------------------- PHY (mlsim port)
def _erfc(x):
    return np.vectorize(math.erfc)(x)


def lora_ser(sf, snr_db):
    """mlsim Channel::loraSer"""
    g = 10.0 ** (np.asarray(snr_db, float) / 10.0)
    x = np.sqrt(2.0 * g * (1 << sf)) - math.sqrt(1.386 * sf + 1.154)
    return np.clip(0.5 * _erfc(x / math.sqrt(2.0)), 0.0, 1.0)


def snr_db(rssi, bw_hz):
    return rssi - (-174.0 + 10 * math.log10(bw_hz) + NF_DB) - IMPL_DB


def _corr1(k, p):
    """<= 1 bad symbol in k"""
    return (1 - p) ** k + k * p * (1 - p) ** (k - 1)


def _block_sizes(nsym, n, d):
    """mlsim symbolLevel group loop: codeword sizes after the first 8 symbols"""
    sizes = Counter()
    g = 8
    while g < nsym:
        for c in range(d):
            k = sum(1 for j in range(n) if g + c + d * j < nsym)
            if k:
                sizes[k] += 1
        g += d * n
    return sizes


def survive(p, nsym, cr, li, explicit=True):
    """P(packet decodes) for per-symbol error rate p (array). cr = 1..4 (4/5..4/8)."""
    p = np.clip(np.asarray(p, float), 1e-300, 1.0)
    n = cr + 4
    tcorr = 1 if cr >= 3 else 0
    logs = np.zeros_like(p)
    if explicit:
        k0 = min(8, nsym)
        logs += np.log(np.maximum(_corr1(k0, p), 1e-300))
        start = 8
    else:
        start = 0
    d = LI_DEPTH if li else 1
    # blocks after the first 8 symbols (explicit) or from symbol 0 (implicit: no header block)
    sizes = Counter()
    g = start
    while g < nsym:
        for c in range(d):
            k = sum(1 for j in range(n) if g + c + d * j < nsym)
            if k:
                sizes[k] += 1
        g += d * n
    for k, cnt in sizes.items():
        s = _corr1(k, p) if tcorr else (1 - p) ** k
        logs += cnt * np.log(np.maximum(s, 1e-300))
    return np.exp(logs)


def ceil_div(a, b):
    return 0 if a <= 0 else (a + b - 1) // b


# ----------------------------------------------------------------------------------------------- MLINK tables
MLINK_GUARD_US = 1500   # mlink_elrs.cpp
MLINK_TURN_US = 1000
PCR_CR = 2              # MLINK_PCR_CR: plain 4/6
UP_MIN_LEN = 11 + 4 + 2  # ground header + MLINK header + CRC
G_MIN = 5 + 4 + 2 + 3
MAX_LEN = 128


class Rung:
    """one MLINK rate (common.cpp rows 10..13) + the tables MlinkPrepareRate builds"""

    def __init__(self, name, idx, sf, bw, cr, li, frame_us, sens):
        self.name, self.idx, self.sf, self.bw, self.cr, self.li = name, idx, sf, bw, cr, li
        self.frame, self.sens = frame_us, sens
        self.pre = 12
        self.pre_q = 4 * self.pre + (25 if sf <= 6 else 17)
        self.ts_ns = int(((1 << sf) * 1_000_000_000 + bw // 2) // bw)
        ts = int((1 << sf) * 1_000_000 // bw)
        self.guard = max(4 * ts, MLINK_GUARD_US)
        self.toa = [self.toa_us(l, False) for l in range(256)]
        tp = [self.toa_us(l, True) for l in range(256)]
        self.tp = tp
        self.plain_fit = []
        P = 0
        for L in range(256):
            while P < MAX_LEN and tp[P + 1] <= self.toa[L]:
                P += 1
            self.plain_fit.append(P if li else min(L, MAX_LEN))
        self.up_max_for = []
        for G in range(MAX_LEN + 1):
            dl_start = frame_us - self.guard - self.toa[G]
            best = 0
            for L in range(1, MAX_LEN + 1):
                if self.toa[L] + MLINK_TURN_US <= dl_start:
                    best = L
            self.up_max_for.append(best)
        self.grant_for = []
        for L in range(MAX_LEN + 1):
            g = 0
            for G in range(G_MIN, MAX_LEN + 1):
                if self.up_max_for[G] >= L:
                    g = G
            self.grant_for.append(g)
        self.up_cap = min(self.up_max_for[G_MIN], MAX_LEN)
        self.g_def = self.grant_for[self.up_cap]
        self.up_share_cap = UP_MIN_LEN
        for L in range(UP_MIN_LEN, self.up_cap + 1):
            if self.toa[L] <= (frame_us - self.guard - MLINK_TURN_US) / 2:
                self.up_share_cap = L
        g_busy = self.grant_for[self.up_share_cap]
        self.seg_ground = self.up_share_cap - 11 - 4 - 2
        self.seg_air = g_busy - 5 - 4 - 2 if g_busy > 15 else 4
        self.rpm = int(self.plain_fit[96] * 1000 / 96) if li else 1000

    def nsym(self, pl, plain):
        sf = self.sf
        if self.li and not plain:
            d = 8 if self.cr == 4 else 6 if self.cr == 2 else 5
            return ceil_div(8 * pl * d + (64 if sf >= 7 else 0) + 20 * d, 4 * sf)
        cr = PCR_CR if plain else self.cr
        return 8 + ceil_div(8 * pl - 4 * sf + 20 + (8 if sf >= 7 else 0), 4 * sf) * (cr + 4)

    def toa_us(self, pl, plain):
        return ((self.pre_q + 4 * self.nsym(pl, plain)) * self.ts_ns + 2000) // 4000

    def p_ok(self, rssi, pl, plain):
        """packet survival on the air for a packet of pl bytes in the configured CR (plain=False) or plain 4/6"""
        p = lora_ser(self.sf, snr_db(rssi, self.bw))
        cr = PCR_CR if plain else self.cr
        return survive(p, self.nsym(pl, plain), cr, self.li and not plain, explicit=True)


RUNGS = [  # name, idx, sf, bw, cfg CR (1..4), LI?, frame us, table RXsensitivity   (common.cpp:58-61, 81-84)
    Rung("M20", 10, 5, 812500, 3, False, 20000, -107),    # MLINK_CR_FAST = 4/7, not LI -> no per-packet CR
    Rung("M60", 11, 6, 406250, 4, True, 60000, -112),     # MLINK_CR_SLOW = LI 4/8
    Rung("M100", 12, 7, 406250, 4, True, 100000, -114),
    Rung("M150", 13, 8, 406250, 4, True, 150000, -117),
]
SEG_MAX_GROUND = min(r.seg_ground for r in RUNGS)   # applySegMax(): smallest body over every prepared rate
SEG_MAX_AIR = min(r.seg_air for r in RUNGS)


def seg_payload(body, seg_max):
    """MlinkRelTx::fill: segments of <= seg_max-2 bytes, 2 B chunk header each, last one truncated to fit"""
    ms = seg_max - 2 if seg_max > 4 else 2
    ms = min(ms, 120)
    w = pay = 0
    while w + 3 <= body:
        n = min(ms, body - w - 2)
        w += n + 2
        pay += n
    return pay


def mlink_dir(r, rssi, direction):
    """per-frame reliable payload bytes and delivery probability for bulk in `direction` ('dl' = air->ground).
    Returns dict with kbit/s of lane bytes (one radio), plus lq, pkt length, CR choice."""
    if direction == "dl":
        g = min(r.grant_for[UP_MIN_LEN], MAX_LEN)   # downlink slot when the uplink is header-only
        hdr = 5 + 4 + 2
        seg_max = SEG_MAX_AIR
        len_cfg, len_pl = g, r.plain_fit[g]
        # the downlink exists only if the (small, configured-CR) uplink was decoded
        p_gate = r.p_ok(rssi, UP_MIN_LEN, False)
    else:
        lu = r.up_cap                                # downlink answers with an ack-only packet
        hdr = 11 + 4 + 2
        seg_max = SEG_MAX_GROUND
        len_cfg, len_pl = lu, r.plain_fit[lu]
        p_gate = np.ones_like(rssi)
    opts = []
    pay_cfg = seg_payload(len_cfg - hdr, seg_max)
    p_cfg = r.p_ok(rssi, len_cfg, False)
    opts.append((pay_cfg * p_cfg * p_gate, pay_cfg, p_cfg, len_cfg, np.zeros_like(rssi)))
    if r.li:
        pay_pl = seg_payload(len_pl - hdr, seg_max)
        p_pl = r.p_ok(rssi, len_pl, True)
        opts.append((pay_pl * p_pl * p_gate, pay_pl, p_pl, len_pl, np.ones_like(rssi)))
    # per-packet CR converges to whichever gives more delivered bytes (mlink_elrs.cpp pcrFeedback: (1-Lp)*rPm vs (1-Ll))
    best = np.zeros_like(rssi)
    bp = np.zeros_like(rssi)
    plain = np.zeros_like(rssi)
    pk = np.zeros_like(rssi)
    plen = np.zeros_like(rssi)
    for g_, pay, ps, ln, isplain in opts:
        better = g_ > best
        best = np.where(better, g_, best)
        bp = np.where(better, ps, bp)
        plain = np.where(better, isplain, plain)
        plen = np.where(better, ln, plen)
    bytes_per_frame = best
    lq = bp * p_gate
    kbps = bytes_per_frame * 8 / (r.frame * 1e-6) / 1000.0     # reliable-lane bytes
    return dict(kbps=kbps, lq=lq, plain=plain, plen=plen, pay_cfg=pay_cfg, len_cfg=len_cfg, len_pl=len_pl,
                pay_pl=opts[-1][1], p_cfg=p_cfg)


def lane_to_frames(k):
    """lane bytes -> MAVLink v2 frame bytes (what the GCS serial port sees)"""
    return k * FTP_FRAME / FTP_REC


# ----------------------------------------------------------------------------------------------- MLINK auto-rate
AR_DOWN_DB, AR_UP_DB, AR_LQ_DOWN, AR_LQ_UP = 0, 4, 0.50, 0.70    # tx_main.cpp:580-589


def auto_rate(lq_by_rung, desc=True):
    """steady-state rung index per RSSI step following mlinkAutoRate. Sweep descending (flying away) or ascending.
    rung order fast -> robust is M20, M60, M100, M150 (sorted by RXsensitivity)."""
    n = len(RUNGS)
    idxs = range(len(RSSI)) if desc else range(len(RSSI) - 1, -1, -1)
    # start: early phase after connecting jumps straight to the fastest rung with >= AR_UP_DB margin
    first = RSSI[0] if desc else RSSI[-1]
    pos = n - 1
    for k in range(n):
        if first - RUNGS[k].sens >= AR_UP_DB:
            pos = k
            break
    out = np.zeros(len(RSSI), int)
    for i in idxs:
        rssi = RSSI[i]
        for _ in range(8):
            lq = lq_by_rung[pos][i]
            margin = rssi - RUNGS[pos].sens
            if (lq < AR_LQ_DOWN or margin < AR_DOWN_DB) and pos + 1 < n:
                pos += 1
                continue
            fastest = -1
            for k in range(pos):
                if rssi - RUNGS[k].sens >= AR_UP_DB:
                    fastest = k
                    break
            if fastest >= 0 and lq >= AR_LQ_UP:
                pos = fastest
                continue
            break
        out[i] = pos
    return out


# ----------------------------------------------------------------------------------------------- mLRS
class MlrsMode:
    def __init__(self, name, sf, cycle_ms, toa_us, sens, compress, flrc=False):
        self.name, self.sf, self.cycle_ms, self.toa_us, self.sens = name, sf, cycle_ms, toa_us, sens
        self.compress, self.flrc = compress, flrc
        self.bw = 812500
        self.freq = 1000.0 / cycle_ms


MLRS_LEN = 91  # FRAME_TX_RX_LEN (common_conf.h:141)
MLRS_MODES = [   # setup.h:619-640 (frame rate), sx128x_driver.h:23-77 (SF/BW/CR LI 4/5, ToA, sensitivity)
    MlrsMode("mLRS 50 Hz (SF5)", 5, 20, 7892, -105, False),
    MlrsMode("mLRS 31 Hz (SF6)", 6, 32, 13418, -108, False),
    MlrsMode("mLRS 19 Hz (SF7, mavlinkX compr.)", 7, 53, 23527, -112, True),
    MlrsMode("mLRS FLRC 111 Hz", 0, 9, 2383, -104, False, flrc=True),
]


def mlrs_pkt_ok(m, rssi, flrc_center):
    if m.flrc:
        # no FLRC PHY in mlsim: logistic around the table sensitivity (the same shape mlsim uses without --phy ber)
        return 1.0 / (1.0 + np.exp(-(rssi - flrc_center) / 0.6))
    p = lora_ser(m.sf, snr_db(rssi, m.bw))
    d = 5
    sf = m.sf
    nsym = ceil_div(8 * MLRS_LEN * d + (64 if sf >= 7 else 0), 4 * sf)       # LI 4/5, implicit header, CRC off
    return survive(p, nsym, 1, True, explicit=False)


def arq_chain(a, b, cnt):
    """mLRS 1-bit stop-and-wait ARQ (arq.h), one direction.  a = P(ack-carrying frame received), b = P(data frame
    received).  States after each data frame: (r retries used, t) with t = N (undelivered, ack parity says nack),
    F (undelivered but the 1-bit ack parity falsely looks acked: follows a given-up payload), D (delivered).
    Returns fresh payloads per cycle, delivered payloads per cycle."""
    S = 3 * (cnt + 1)
    ix = lambda r, t: r * 3 + t
    P = np.zeros((S, S))
    Rf = np.zeros(S)
    Rd = np.zeros(S)
    N, F, D = 0, 1, 2
    for r in range(cnt + 1):
        for t in range(3):
            s = ix(r, t)
            outs = []   # (prob, pre-state (r,t), fresh?)
            # ack path received
            if t in (F, D):
                outs.append((a, (0, N), 1))
            else:
                if r + 1 <= cnt:
                    outs.append((a, (r + 1, N), 0))
                else:
                    outs.append((a, (0, F), 1))
            # ack path missed -> counts as nack
            if r + 1 <= cnt:
                outs.append((1 - a, (r + 1, t), 0))
            else:
                outs.append((1 - a, (0, F if t == N else N), 1))
            for pr, (r2, t2), fr in outs:
                Rf[s] += pr * fr
                if t2 == D:
                    P[s, ix(r2, D)] += pr
                else:   # data frame
                    P[s, ix(r2, D)] += pr * b
                    P[s, ix(r2, t2)] += pr * (1 - b)
                    Rd[s] += pr * b
    A = P.T - np.eye(S)
    A[-1, :] = 1.0
    rhs = np.zeros(S)
    rhs[-1] = 1.0
    pi = np.linalg.lstsq(A, rhs, rcond=None)[0]
    return float(pi @ Rf), float(pi @ Rd)


def mlrs_goodput(m, pk, chunk):
    """kbit/s of MAVLink v2 frame bytes delivered intact, bulk FTP-sized messages, for one RSSI point (pk = P(frame))."""
    if pk <= 1e-9:
        return 0.0
    if m.flrc:
        cands = [3, 2, 1]
        thr = {3: 0.8, 2: 0.7, 1: 0.0}
    else:
        cands = [2, 1]
        thr = {2: 0.8, 1: 0.0}
    for cnt in cands:     # SetRetryCntAuto: retries follow the fraction of fresh frames (frame_cnt)
        f, d = arq_chain(pk, pk, cnt)
        if f >= thr[cnt]:
            break
    if d <= 0:
        return 0.0
    q = min(1.0, d / f)    # a fresh payload eventually reaches the far end
    m_air = FTP_FRAME / (1.15 if m.compress else 1.0)   # bytes of the message in the serial stream the link carries
    # message survives iff every chunk it overlaps is delivered (a lost chunk resets the parser: the partial message
    # is wasted); random alignment of the message start inside a chunk
    ns = np.array([math.ceil((o + m_air) / chunk) for o in range(chunk)])
    surv = float(np.mean(q ** ns))
    msgs_per_s = f * m.freq * chunk / m_air
    return msgs_per_s * surv * FTP_FRAME * 8 / 1000.0


# ----------------------------------------------------------------------------------------------- main
def half_point(y):
    """highest RSSI (scanning down from strong) where goodput has fallen below 50 % of its own maximum"""
    y = np.asarray(y, float)
    pk = np.nanmax(y)
    if pk <= 0:
        return None
    for i in range(int(np.argmax(y)), len(y)):
        if y[i] < 0.5 * pk:
            return float(RSSI[i])
    return None


FOOT_AWGN = ("Model: AWGN, no fading, 266 B FTP frames. MLINK auto-rate with per-packet CR and selective-repeat ARQ. "
             "mLRS 1-bit ARQ; mavlinkX compression in 19 Hz only.")


def main(out_png=None, out_csv=None, foot=FOOT_AWGN, flrc_center=None, title="MAVLink goodput vs RSSI, 2.4 GHz SX1280: ELRS MLINK vs mLRS (modeled)"):
    """flrc_center given -> skip the PHY sanity block (used by the sibling noisy script, which patches the PHY)"""
    out_png = out_png or os.path.join(HERE, "mlrs_compare.png")
    out_csv = out_csv or os.path.join(HERE, "mlrs_compare.csv")
    R = RSSI

    # ---- table / PHY sanity: where does the PHY say 50 % PER, against the firmware's RXsensitivity?
    fine = np.arange(-125, -90, 0.05)
    if flrc_center is None:
        flrc_center = _sanity(fine)
    return _run(out_png, out_csv, foot, flrc_center, title)


def _sanity(fine):
    print("PHY 50% packet-error point vs table sensitivity (dBm):")
    phy50 = {}
    for r in RUNGS:
        ok = r.p_ok(fine, r.len_cfg if False else MAX_LEN, False)
        x = fine[np.argmax(ok >= 0.5)]
        phy50[r.name] = x
        print(f"  {r.name:5s} 128 B cfg-CR: {x:7.2f}   table {r.sens}")
    d50 = []
    for m in MLRS_MODES:
        if m.flrc:
            continue
        ok = mlrs_pkt_ok(m, fine, 0)
        x = fine[np.argmax(ok >= 0.5)]
        phy50[m.name] = x
        d50.append(x - m.sens)
        print(f"  {m.name:34s} 91 B: {x:7.2f}   table {m.sens}")
    flrc_center = -104 + float(np.mean(d50))
    print(f"  FLRC logistic centre set to {flrc_center:.2f} (table -104 plus the mean LoRa PHY-minus-table offset)")
    return flrc_center


def _run(out_png, out_csv, foot, flrc_center, fig_title):
    R = RSSI

    print("\nMLINK tables (ported from MlinkPrepareRate):")
    for r in RUNGS:
        g = min(r.grant_for[UP_MIN_LEN], MAX_LEN)
        print(f"  {r.name}: ToA(128 B cfg) {r.toa[128]} us, guard {r.guard}, upCap {r.up_cap}, DL grant (17 B uplink) {g} B"
              f" (plain fit {r.plain_fit[g]}), upShareCap {r.up_share_cap}, segAir {r.seg_air}, segGround {r.seg_ground}")
    print(f"  segMax ground {SEG_MAX_GROUND} -> segment {SEG_MAX_GROUND - 2} B, air {SEG_MAX_AIR} -> segment {SEG_MAX_AIR - 2} B")

    res = {}   # name -> kbit/s arrays (MAVLink frame bytes)
    for direction in ("dl", "ul"):
        per = [mlink_dir(r, R, direction) for r in RUNGS]
        lqs = [p["lq"] for p in per]
        desc = auto_rate(lqs, True)
        asc = auto_rate(lqs, False)
        for r, p in zip(RUNGS, per):
            res[(direction, f"MLINK {r.name} (1 radio)")] = lane_to_frames(p["kbps"])
        env = np.array([lane_to_frames(per[desc[i]]["kbps"][i]) for i in range(len(R))])
        env_up = np.array([lane_to_frames(per[asc[i]]["kbps"][i]) for i in range(len(R))])
        res[(direction, "MLINK auto-rate")] = env
        res[(direction, "MLINK auto-rate (ascending sweep)")] = env_up
        res[(direction, "MLINK Speed auto-rate")] = 2 * env
        res[(direction, "MLINK Speed auto-rate (ascending sweep)")] = 2 * env_up
        res[(direction, "MLINK rung chosen (descending)")] = np.array([RUNGS[i].idx for i in desc], float)
        res[(direction, "MLINK rung chosen (ascending)")] = np.array([RUNGS[i].idx for i in asc], float)
        res[(direction, "MLINK per-packet CR plain share (auto)")] = np.array([per[desc[i]]["plain"][i] for i in range(len(R))])
        if direction == "dl":
            print("\nMLINK downlink strong-signal view (per rung): payload B/frame cfg / plain, kbit/s lane bytes, as FTP file bytes")
            for r, p in zip(RUNGS, per):
                k = float(p["kbps"][0])
                print(f"  {r.name}: cfg {p['len_cfg']} B -> {p['pay_cfg']} B payload; plain {p['len_pl']} B -> {p['pay_pl']} B;"
                      f" lane {k:6.2f} kbit/s, file bytes {k * FTP_FILE_BYTES / FTP_REC:6.2f}")
            sw_dn = [(float(R[i]), RUNGS[desc[i]].name, RUNGS[desc[i - 1]].name) for i in range(1, len(R)) if desc[i] != desc[i - 1]]
            sw_up = [(float(R[i]), RUNGS[asc[i]].name, RUNGS[asc[i + 1]].name) for i in range(len(R) - 2, -1, -1) if asc[i] != asc[i + 1]]
            print("  descending switches (RSSI where it lands on new rung):", sw_dn)
            print("  ascending switches:", sw_up)
            res["_sw_dn"] = sw_dn
            res["_sw_up"] = sw_up

    # ---- mLRS
    for m in MLRS_MODES:
        pk = np.array([float(mlrs_pkt_ok(m, np.array([x]), flrc_center)[0]) for x in R])
        res[("dl", m.name)] = np.array([mlrs_goodput(m, p, 82) for p in pk])
        res[("ul", m.name)] = np.array([mlrs_goodput(m, p, 64) for p in pk])
        res[("pk", m.name)] = pk
    # 19 Hz without compression (random file data), for the CSV / report
    m19 = MLRS_MODES[2]
    nc = MlrsMode(m19.name, m19.sf, m19.cycle_ms, m19.toa_us, m19.sens, False)
    pk19 = res[("pk", m19.name)]
    res[("dl", "mLRS 19 Hz no compression")] = np.array([mlrs_goodput(nc, p, 82) for p in pk19])
    res[("ul", "mLRS 19 Hz no compression")] = np.array([mlrs_goodput(nc, p, 64) for p in pk19])

    # ---- CSV
    cols = []
    for direction in ("dl", "ul"):
        for k in res:
            if isinstance(k, tuple) and k[0] == direction:
                cols.append(k)
    with open(out_csv, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["rssi_dbm"] + [f"{'down' if k[0] == 'dl' else 'up'}: {k[1]}" for k in cols] + [f"packet_ok: {m.name}" for m in MLRS_MODES])
        for i, x in enumerate(R):
            w.writerow([f"{x:.0f}"] + [f"{res[k][i]:.3f}" for k in cols] + [f"{res[('pk', m.name)][i]:.4f}" for m in MLRS_MODES])
    print("\nwrote", out_csv)

    # ---- 50 % points
    half = {}
    for k in res:
        if isinstance(k, tuple) and k[0] in ("dl", "ul") and "rung chosen" not in k[1] and "plain share" not in k[1]:
            half[k] = half_point(res[k])

    # ---- plot
    C_ML = "#0b5fa5"
    C_SP = "#00897b"
    mlrs_col = {"mLRS 50 Hz (SF5)": "#d9480f", "mLRS 31 Hz (SF6)": "#b8860b", "mLRS 19 Hz (SF7, mavlinkX compr.)": "#8e24aa",
                "mLRS FLRC 111 Hz": "#c2185b"}
    fig, axes = plt.subplots(2, 1, figsize=(11, 9), sharex=True)
    for ax, direction, title in ((axes[0], "dl", "Downlink (FC to GCS)"),
                                 (axes[1], "ul", "Uplink (GCS to FC)")):
        floor = 1e-3
        def pl(y):
            y = np.asarray(y, float)
            return y
        for m in MLRS_MODES:
            ax.plot(R, pl(res[(direction, m.name)]), color=mlrs_col[m.name], lw=1.8, label=m.name)
        ax.plot(R, pl(res[(direction, "MLINK Speed auto-rate")]), color=C_SP, lw=3.0, label="MLINK Speed (2 radios)")
        ax.plot(R, pl(res[(direction, "MLINK auto-rate")]), color="#08306b", lw=3.0, label="MLINK (1 radio)")
        ax.set_ylim(0, 90)
        ax.set_xlim(-90, -122)
        ax.grid(True, which="major", alpha=0.3)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_ylabel("kbit/s")
        ax.set_title(title, loc="left", fontsize=12, fontweight="bold")
    axes[1].set_xlabel("RSSI (dBm)")
    h, l = axes[0].get_legend_handles_labels()
    order = [len(h) - 1, len(h) - 2] + list(range(len(h) - 2))
    axes[0].legend([h[i] for i in order], [l[i] for i in order], loc="upper right", fontsize=9, frameon=False)
    fig.suptitle(fig_title, fontsize=13, y=0.99)
    fig.text(0.01, 0.005, foot, fontsize=8, va="bottom", color="#555")
    fig.tight_layout(rect=(0, 0.05 if chr(10) in foot else 0.025, 1, 0.97))
    fig.savefig(out_png, dpi=130)
    print("wrote", out_png)

    # ---- headline numbers
    def at(k, x):
        return float(res[k][int(np.argmin(abs(R - x)))])
    def zero(k):
        y = res[k]
        nz = np.where(y > 0.05)[0]
        return float(R[nz[-1]]) if len(nz) else None
    print("\nHeadline (downlink kbit/s of MAVLink frame bytes; uplink in brackets):")
    names = ["MLINK auto-rate", "MLINK Speed auto-rate"] + [m.name for m in MLRS_MODES]
    for n in names:
        row = " ".join(f"{x}: {at(('dl', n), x):7.2f} ({at(('ul', n), x):6.2f})" for x in (-70, -90, -105, -110, -115, -120))
        print(f"  {n:36s} {row}   50%pt dl {half[('dl', n)]}  last>0.05 dl {zero(('dl', n))} ul {zero(('ul', n))}")
    for n in ("MLINK auto-rate (ascending sweep)",):
        print("  ascending:", " ".join(f"{x}: {at(('dl', n), x):7.2f}" for x in (-70, -90, -105, -110, -115, -120)))
    print("  peak dl:", {n: round(float(np.max(res[('dl', n)])), 2) for n in names})
    print("  19 Hz without compression, dl:", " ".join(f"{x}: {at(('dl', 'mLRS 19 Hz no compression'), x):6.2f}" for x in (-90, -105, -110, -115)))
    print("  mLRS arq cnt example (a=b=0.9): fresh/deliv", arq_chain(0.9, 0.9, 2), arq_chain(0.9, 0.9, 1))
    print("  50% points:", {f"{k[0]}:{k[1]}": v for k, v in half.items() if 'ascending' not in k[1] and 'no compression' not in k[1] and '1 radio' not in k[1]})
    return res


if __name__ == "__main__":
    main()
