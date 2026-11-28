#!/usr/bin/env python3
"""mlrs_compare with a noisier channel: Rician block fading + co-located short 2.4 GHz interference bursts.

Sibling of mlrs_compare.py: it patches that module's packet-survival functions and re-runs its pipeline (same MLINK
tables, per-packet CR choice, auto-rate descending sweep, mLRS ARQ chain), so only the channel differs.
Writes mlrs_compare_noisy.png / .csv; the AWGN chart (mlrs_compare.png) is regenerated unchanged.

Channel model (MODEL, not measurement):
 1. Fading: every packet sees an independent Rician power gain g (K = 6 dB, E[g] = 1).  The plotted RSSI is the mean.
    P(packet ok) = integral over g of PER_awgn(SNR + 10 log10 g) f(g) dg, evaluated on a 4000-point grid.
 2. Bursts: Poisson 10/s, 3 ms each, wipes every symbol it overlaps (on-channel every time, no hop dodging).
    Per packet, the burst start is integrated over every offset (step = symbol/4) against the packet layout:
      preamble+sync overlap          -> packet lost (mlsim rule)
      explicit-header first block    -> 4/8, tolerates <= 2 wiped symbols
      payload                        -> tolerance T wiped symbols by coding: 4/5, 4/6 = 0; plain 4/7 = 1.6; plain 4/8 = 2;
                                        MLINK LI 4/8 = 24 (bench, after the fix).  1.6 means: 1 wiped symbol survives,
                                        2 survive with probability 0.6, 3+ do not.
    Killing bursts form a thinned Poisson process, P(no kill) = exp(-rate * integral of kill-probability dx).
    Burst length in symbols is 3 ms / Ts, so it differs by mode (SF5/812k: 76 symbols, SF8/406k: 4.8).
    mLRS LoRa: LI 4/5, implicit header (sx128x_driver.h:23-77), tolerance 0 -> any overlap loses the frame.
    FLRC: any overlap loses the frame.
 AWGN symbol errors and burst symbol hits are combined as independent survival factors (slightly optimistic: they would
 share the same correction budget).
"""
import math
import os
from functools import lru_cache

import numpy as np

import mlrs_compare as mc

K_DB = 6.0
BURST_RATE = 10.0          # per second
BURST_S = 3e-3
T_PLAIN = {1: 0.0, 2: 0.0, 3: 1.6, 4: 2.0}   # wiped-symbol tolerance of plain CR 4/5..4/8 (SX1280 bench)
T_LI = 24.0                                    # MLINK LI 4/8
T_HDR = 2.0                                    # first 8 symbols, always 4/8 normal interleave

try:
    from scipy.special import erfc as _fast_erfc, i0e
    mc._erfc = lambda x: _fast_erfc(x)
except ImportError:                            # numpy-only fallback
    i0e = lambda x: np.exp(-np.abs(x)) * np.i0(x)

# ---- fading grid: noncentral chi-square (Rician power) pdf, E[g] = 1
_K = 10 ** (K_DB / 10)
_G = (np.arange(4000) + 0.5) * 0.002                      # g = 0..8
_PDF = (_K + 1) * i0e(2 * np.sqrt(_K * (_K + 1) * _G)) * np.exp(2 * np.sqrt(_K * (_K + 1) * _G) - _K - (_K + 1) * _G)
_W = _PDF / _PDF.sum()
G_DB = 10 * np.log10(_G)
assert abs((_W * _G).sum() - 1) < 0.01


def fade_avg(fn, rssi):
    """integrate fn(rssi_dBm_array_2d) over the fading distribution"""
    rssi = np.atleast_1d(np.asarray(rssi, float))
    S = rssi[:, None] + G_DB[None, :]
    return (fn(S) * _W[None, :]).sum(axis=1)


# ---- bursts
def _wipes(a, b, xs, xe, ts):
    """symbols of region [a,b) (symbol grid starting at a) intersected by the burst (xs, xe)"""
    lo, hi = np.maximum(xs, a), np.minimum(xe, b)
    n = np.ceil((hi - a) / ts - 1e-9) - np.floor((lo - a) / ts + 1e-9)
    return np.where(hi > lo, n, 0)


def _surv_n(n, T):
    k = math.floor(T)
    f = T - k
    return np.where(n <= k, 1.0, np.where((n == k + 1) & (f > 0), f, 0.0))


@lru_cache(maxsize=None)
def burst_factor(sf, bw, pre, nsym, explicit, T):
    ts = (1 << sf) / bw
    P = pre + (6.25 if sf <= 6 else 4.25)
    a1 = P * ts
    hdr_end = a1 + (8 * ts if explicit else 0.0)
    end = (P + nsym) * ts
    h = ts / 4
    xs = np.arange(-BURST_S, end, h)
    xe = xs + BURST_S
    kill = (xs < a1) & (xe > 0)                                     # preamble / sync
    if explicit:
        kill |= _wipes(a1, hdr_end, xs, xe, ts) > T_HDR
    pay = _wipes(hdr_end, end, xs, xe, ts)
    kill_p = np.where(kill, 1.0, 1.0 - _surv_n(pay, T))
    return float(math.exp(-BURST_RATE * kill_p.sum() * h))


def noisy_p_ok(self, rssi, pl, plain):
    nsym = self.nsym(pl, plain)
    cr = mc.PCR_CR if plain else self.cr
    li = self.li and not plain
    ok = fade_avg(lambda S: mc.survive(mc.lora_ser(self.sf, mc.snr_db(S, self.bw)), nsym, cr, li, explicit=True), rssi)
    T = T_LI if li else T_PLAIN[cr]
    return ok * burst_factor(self.sf, self.bw, self.pre, nsym, True, T)


_AWGN_FLRC_CENTER = None


def noisy_mlrs_pkt_ok(m, rssi, flrc_center):
    rssi = np.atleast_1d(np.asarray(rssi, float))
    if m.flrc:
        ok = fade_avg(lambda S: 1.0 / (1.0 + np.exp(-(S - flrc_center) / 0.6)), rssi)
    else:
        d = 5
        nsym = mc.ceil_div(8 * mc.MLRS_LEN * d + (64 if m.sf >= 7 else 0), 4 * m.sf)
        ok = fade_avg(lambda S: mc.survive(mc.lora_ser(m.sf, mc.snr_db(S, m.bw)), nsym, 1, True, explicit=False), rssi)
    return ok * math.exp(-BURST_RATE * (m.toa_us * 1e-6 + BURST_S))      # tolerance 0: any overlap kills


def main():
    here = mc.HERE
    awgn = mc.main()                                     # unchanged AWGN chart + csv
    # FLRC centre from the AWGN calibration (do not recalibrate on the noisy PHY)
    fine = np.arange(-125, -90, 0.05)
    d50 = []
    for m in mc.MLRS_MODES:
        if not m.flrc:
            d50.append(fine[np.argmax(mc.mlrs_pkt_ok(m, fine, 0) >= 0.5)] - m.sens)
    center = -104 + float(np.mean(d50))

    orig_p_ok, orig_mlrs = mc.Rung.p_ok, mc.mlrs_pkt_ok
    mc.Rung.p_ok = noisy_p_ok
    mc.mlrs_pkt_ok = noisy_mlrs_pkt_ok
    print("\nburst survival factors (per packet, no fading):")
    for r in mc.RUNGS:
        for plain in ([False, True] if r.li else [False]):
            for pl in (17, 96, 128):
                n = r.nsym(pl, plain)
                cr = mc.PCR_CR if plain else r.cr
                T = T_LI if (r.li and not plain) else T_PLAIN[cr]
                print(f"  {r.name} {'plain 4/6' if plain else 'cfg':9s} {pl:3d} B: {burst_factor(r.sf, r.bw, r.pre, n, True, T):.3f}"
                      f"   (burst = {BURST_S / ((1 << r.sf) / r.bw):.1f} symbols)")
    for m in mc.MLRS_MODES:
        print(f"  {m.name}: {math.exp(-BURST_RATE * (m.toa_us * 1e-6 + BURST_S)):.3f}")
    foot = ("Model: Rician block fading K=6 dB per packet (mean RSSI plotted) + Poisson 3 ms bursts at 10/s wiping the symbols they hit\n"
            "(bench tolerances: 4/7 1.6 sym, 4/8 2, MLINK LI 24, 4/5-4/6 0; mLRS LI 4/5 and FLRC: any overlap loses the frame).\n"
            "266 B FTP frames; MLINK auto-rate with per-packet CR; AWGN and burst losses combined as independent.")
    noisy = mc.main(out_png=os.path.join(here, "mlrs_compare_noisy.png"), out_csv=os.path.join(here, "mlrs_compare_noisy.csv"),
                    foot=foot, flrc_center=center,
                    title="MAVLink goodput vs RSSI, noisy channel (fading + bursts): ELRS MLINK vs mLRS (modeled)")
    mc.Rung.p_ok, mc.mlrs_pkt_ok = orig_p_ok, orig_mlrs

    print("\nAWGN vs noisy, downlink kbit/s (uplink in brackets):")
    R = mc.RSSI
    best = lambda res, x: max(((res[("dl", m.name)][int(np.argmin(abs(R - x)))], m.name) for m in mc.MLRS_MODES))
    for x in (-90, -105, -110, -115):
        i = int(np.argmin(abs(R - x)))
        row = []
        for n in ("MLINK auto-rate", "MLINK Speed auto-rate"):
            row.append(f"{n}: {awgn[('dl', n)][i]:.1f} -> {noisy[('dl', n)][i]:.1f} ({awgn[('ul', n)][i]:.1f} -> {noisy[('ul', n)][i]:.1f})")
        ba, bn = best(awgn, x), best(noisy, x)
        row.append(f"best mLRS: {ba[0]:.1f} [{ba[1][:12]}] -> {bn[0]:.1f} [{bn[1][:12]}]")
        print(f"  {x}: " + " | ".join(row))
    for m in mc.MLRS_MODES:
        print("  noisy", m.name, " ".join(f"{x}: {noisy[('dl', m.name)][int(np.argmin(abs(R - x)))]:.1f}" for x in (-90, -100, -105, -110, -115)))
    print("  noisy MLINK rung/plain share @-90,-100,-105,-110,-115:",
          [(noisy[('dl', 'MLINK rung chosen (descending)')][int(np.argmin(abs(R - x)))],
            noisy[('dl', 'MLINK per-packet CR plain share (auto)')][int(np.argmin(abs(R - x)))]) for x in (-90, -100, -105, -110, -115)])
    print("  noisy switches:", noisy["_sw_dn"])


if __name__ == "__main__":
    main()
