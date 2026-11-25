"""mlsim --phy ber: symbol-level Monte Carlo with interference bursts and (long) interleaving.

Per packet: random symbol errors at the AWGN SER, plus Poisson interference bursts that corrupt every symbol they
overlap (a burst over the preamble/sync loses the packet). Decoding: the first 8 payload symbols are a CR 4/8 block;
then codewords of n = CR+4 symbols. Normal interleaving: a codeword = one block of n consecutive symbols. Long
interleaving (mode li=1): a codeword's symbols are spread liDepth apart inside a group of liDepth*n symbols, so a burst
of b symbols costs each codeword ~b/liDepth symbols. A codeword survives t bad symbols: 1 for 4/7, 4/8, else 0."""
import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "emu", "mlsim.cpp")
s = open(p, encoding="utf-8").read()


def rep(old, new, count=1):
    global s
    assert s.count(old) == count, (s.count(old), old[:90])
    s = s.replace(old, new)


rep('''    bool phyBer = false;            // --phy ber: SNR -> symbol errors -> per-block survival (length and CR aware)''',
    '''    bool phyBer = false;            // --phy ber: SNR -> symbol errors -> per-block survival (length and CR aware)
    int liDepth = 8;                // --lidepth: long-interleaving spread (symbols between a codeword's symbols)''')
rep('''            double snr = rxPower(t, down) + fadeDb - (-174 + 10 * log10((double)lo.bwHz) + nfDb) - implDb;
            ok = u(rng) < packetOk(lo, len, loraSer(lo.sf, snr));
        }
        else
            ok = u(rng) < 1.0 / (1.0 + exp(-margin / softDb));
        if (ok && intfRate > 0 && u(rng) < 1 - exp(-intfRate * (toaUs + intfUs) * 1e-6)) ok = false;''', '''            double snr = rxPower(t, down) + fadeDb - (-174 + 10 * log10((double)lo.bwHz) + nfDb) - implDb;
            ok = symbolLevel(rng, lo, len, loraSer(lo.sf, snr));
        }
        else
        {
            ok = u(rng) < 1.0 / (1.0 + exp(-margin / softDb));
            if (ok && intfRate > 0 && u(rng) < 1 - exp(-intfRate * (toaUs + intfUs) * 1e-6)) ok = false;
        }''')
rep('''    // probability a packet of len bytes survives, given per-symbol error rate p''', '''    // symbol-level decode of one packet: AWGN symbol errors at rate p + interference bursts, normal or long interleaving
    bool symbolLevel(std::mt19937 &rng, const MlinkLora &lo, uint16_t len, double p) const
    {
        std::uniform_real_distribution<double> u(0, 1);
        const double ts = (double)(1u << lo.sf) * 1e6 / (double)lo.bwHz;           // symbol time, us
        const double preUs = (lo.preamble + (lo.sf <= 6 ? 6.25 : 4.25)) * ts;     // preamble + sync
        const int nsym = (int)mlinkPayloadSymbols(lo, len);
        static thread_local std::vector<char> bad;
        bad.assign(nsym, 0);
        if (intfRate > 0)
        {
            const double span = preUs + nsym * ts + intfUs;
            std::poisson_distribution<int> pk(intfRate * span * 1e-6);
            for (int k = pk(rng); k > 0; k--)
            {
                double s0 = u(rng) * span - intfUs, s1 = s0 + intfUs;            // burst, relative to packet start
                if (s0 < preUs && s1 > 0)
                    return false;                                                // preamble/sync hit: packet missed
                int a = std::max(0, (int)((s0 - preUs) / ts)), b = std::min(nsym - 1, (int)((s1 - preUs) / ts));
                for (int i = a; i <= b; i++) bad[i] = 1;
            }
        }
        if (p > 0)
            for (int i = 0; i < nsym; i++)
                if (!bad[i] && u(rng) < p) bad[i] = 1;
        // first block: 8 symbols at 4/8, normal interleaving, corrects 1
        int nb0 = 0;
        for (int i = 0; i < std::min(8, nsym); i++) nb0 += bad[i];
        if (nb0 > 1) return false;
        const int n = lo.cr + 4, tcorr = lo.cr >= 3 ? 1 : 0;
        const int d = lo.longInterleave ? std::max(1, liDepth) : 1;
        for (int g = 8; g < nsym; g += d * n)                                    // interleaving groups
            for (int c = 0; c < d; c++)
            {
                int cnt = 0;
                for (int j = 0; j < n; j++)
                {
                    int i = g + c + d * j;
                    if (i < nsym) cnt += bad[i];
                }
                if (cnt > tcorr) return false;
            }
        return true;
    }
    // probability a packet of len bytes survives, given per-symbol error rate p''')
rep('''        else if (a == "--impl") ch.implDb = atof(nx().c_str());''', '''        else if (a == "--impl") ch.implDb = atof(nx().c_str());
        else if (a == "--lidepth") ch.liDepth = atoi(nx().c_str());''')
open(p, "w", encoding="utf-8", newline="\n").write(s)
print("patched")
