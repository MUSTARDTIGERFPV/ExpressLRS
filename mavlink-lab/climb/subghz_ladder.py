import math

# Semtech sub-GHz ToA (SX126x/LR11xx style; SX127x same for SF7+), CRC off, explicit header unless ih
def toa_us(sf, bw_khz, cr, pl, ih=False, pre=8, sx127x=False):
    ts = (2 ** sf) / bw_khz * 1000.0  # us
    de = 1 if ts > 16000 else 0
    hdr = 0 if ih else 20
    if sf <= 6 and not sx127x:
        nbits = 8 * pl - 4 * sf + hdr
        npre = pre + 6.25
        nsym = 8 + math.ceil(max(nbits, 0) / (4 * sf)) * (cr + 4)
    else:
        nbits = 8 * pl - 4 * sf + 8 + hdr
        npre = pre + 4.25
        nsym = 8 + math.ceil(max(nbits, 0) / (4 * (sf - 2 * de))) * (cr + 4)
    return (npre + nsym) * ts, ts

SENS = {  # ELRS-table style sensitivities, BW500 (dBm); BW1000 = -3 dB worse, BW250 3 dB better
    5: -111, 6: -112, 7: -117, 8: -120, 9: -123, 10: -125.5}

GUARD, TURN = 1500, 1000
UP = 40      # uplink bytes (RC + header + some data)
DN = 128     # downlink max
DN_HDR, UP_HDR = 11, 17


def frame(sf, bw, crd, cru, ih=False, sx127x=False, dn=DN, up=UP):
    tu, ts = toa_us(sf, bw, cru, up, ih, sx127x=sx127x)
    td, _ = toa_us(sf, bw, crd, dn, ih, sx127x=sx127x)
    guard = max(GUARD, 4 * ts)
    f = tu + td + 2 * TURN + guard
    return f, tu, td, ts


if __name__ != "__main__":
    pass
rows = [
    # name, sf, bw, cr(down), cr(up), ih, sx127x
    ("LR2021 SF5/1000", 5, 1000, 2, 2, False, False),
    ("LR2021 SF6/1000", 6, 1000, 2, 2, False, False),
    ("LR SF5/500", 5, 500, 2, 2, False, False),
    ("LR SF6/500", 6, 500, 2, 2, False, False),
    ("SX127x SF6/500 IH 4/6", 6, 500, 2, 2, True, True),
    ("all SF7/500 4/6", 7, 500, 2, 2, False, False),
    ("all SF8/500 4/6", 8, 500, 2, 2, False, False),
    ("all SF9/500 4/6", 9, 500, 2, 2, False, False),
    ("all SF10/500 4/6", 10, 500, 2, 2, False, False),
    ("all SF7/500 4/8", 7, 500, 4, 4, False, False),
    ("all SF8/500 4/8", 8, 500, 4, 4, False, False),
    ("all SF9/500 4/8", 9, 500, 4, 4, False, False),
]
print(f"{'mode':24s} {'Ts us':>7s} {'ToAup':>7s} {'ToAdn':>7s} {'frame ms':>8s} {'dn kbit/s':>9s} {'sens':>6s}")
for n, sf, bw, crd, cru, ih, sx in rows:
    f, tu, td, ts = frame(sf, bw, crd, cru, ih, sx)
    fr = math.ceil(f / 5000) * 5  # round frame up to 5 ms
    kb = (DN - DN_HDR) * 8 / fr
    s = SENS[sf] + (3 if bw == 1000 else 0) + (1 if crd == 2 else 0) * 0
    print(f"{n:24s} {ts:7.0f} {tu/1000:7.1f} {td/1000:7.1f} {fr:8d} {kb:9.1f} {s:6.1f}")

# 255 B downlink on fast LR rungs
for n, sf, bw in (("LR2021 SF5/1000 255B", 5, 1000), ("LR SF5/500 255B", 5, 500), ("LR SF6/500 255B", 6, 500)):
    f, tu, td, ts = frame(sf, bw, 2, 2, dn=255)
    fr = math.ceil(f / 5000) * 5
    print(f"{n:24s} {ts:7.0f} {tu/1000:7.1f} {td/1000:7.1f} {fr:8d} {(255-DN_HDR)*8/fr:9.1f}")
