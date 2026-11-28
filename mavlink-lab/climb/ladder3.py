import math
from subghz_ladder import toa_us
GUARD, TURN = 1500, 1000
def plan(name, sf, bw, sens, sizecr, dn=128, up=40, ih=False, sx=False, grid=10):
    tu, ts = toa_us(sf, bw, sizecr, up, ih, sx127x=sx)
    td, _ = toa_us(sf, bw, sizecr, dn, ih, sx127x=sx)
    g = max(GUARD, 4*ts)
    f = tu + td + 2*TURN + g
    fr = math.ceil(f/(grid*1000))*grid
    slack = fr*1000 - (tu + 2*TURN + g)
    def fit(cr):
        pl = 12
        while pl < 255 and toa_us(sf, bw, cr, pl+1, ih, sx127x=sx)[0] <= slack: pl += 1
        return pl
    p6, p8 = fit(2), fit(4)
    k = lambda pl: (pl-11)*8/fr
    print(f"{name:20s} {fr:4d} ms | 4/6 {p6:3d} B {k(p6):5.1f} | 4/8 {p8:3d} B {k(p8):5.1f} kbit/s | sens {sens:6.1f} | RC {1000/fr:4.1f} Hz | dwell ok {fr<400}")
print("2.4 reference: M20 SF5/812 ~40 kbit/s -107 | M60 -112 | M100 -114 | M150 -117 (2.4 GHz has ~8.5 dB more path loss than 915)")
plan("S20  LR2021 SF5/1000", 5, 1000, -108, 2)
plan("S40  LR SF5/500",      5, 500, -111, 2)
plan("S60  LR SF6/500",      6, 500, -113.5, 2)
plan("S60i SX127x SF6 IH",   6, 500, -112, 2, ih=True, sx=True)
plan("S120 SF7/500",         7, 500, -117, 4)
plan("S200 SF8/500",         8, 500, -120, 4)
plan("S360 SF9/500",         9, 500, -123, 4)
