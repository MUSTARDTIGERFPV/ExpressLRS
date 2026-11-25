"""Add a physics-based packet success model to mlsim (--phy ber): per-packet SNR -> LoRa symbol error rate
(Elshabrawy & Robert AWGN approximation) -> per-coding-block survival (CR 4/7, 4/8 correct one bad symbol per block,
4/5 and 4/6 none; the first 8 symbols are always 4/8). Length- and CR-dependent, no hand-tuned coding gains."""
import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "emu", "mlsim.cpp")
s = open(p, encoding="utf-8").read()


def rep(old, new, count=1):
    global s
    assert s.count(old) == count, (s.count(old), old[:80])
    s = s.replace(old, new)


rep('''    double softDb = 0.6;
''', '''    double softDb = 0.6;
    bool phyBer = false;            // --phy ber: SNR -> symbol errors -> per-block survival (length and CR aware)
    double nfDb = 6, implDb = 2;    // receiver noise figure and implementation loss for --phy ber
    static double qfunc(double x) { return 0.5 * erfc(x / sqrt(2.0)); }
    // LoRa noncoherent symbol error rate in AWGN (Elshabrawy & Robert 2018)
    static double loraSer(int sf, double snrDb)
    {
        double g = pow(10.0, snrDb / 10.0);
        return qfunc(sqrt(2.0 * g * (double)(1u << sf)) - sqrt(1.386 * sf + 1.154));
    }
    // probability a packet of len bytes survives, given per-symbol error rate p
    static double packetOk(const MlinkLora &lo, uint16_t len, double p)
    {
        uint32_t nsym = mlinkPayloadSymbols(lo, len); // includes the 8-symbol first block
        int n = lo.cr + 4;
        auto corr1 = [&](int k) { return pow(1 - p, k) + k * p * pow(1 - p, k - 1); }; // <= 1 bad symbol in k
        double first = corr1(8);
        double rest = nsym > 8 ? (double)(nsym - 8) / n : 0;
        double blk = lo.cr >= 3 ? corr1(n) : pow(1 - p, n);
        return first * pow(blk, rest);
    }
''')
rep('''    std::pair<bool, double> packet(std::mt19937 &rng, double t, bool down, const Mode &m, uint32_t toaUs) const
    {''', '''    std::pair<bool, double> packet(std::mt19937 &rng, double t, bool down, const Mode &m, uint32_t toaUs, uint16_t len = 0) const
    {''')
rep('''        double margin = rxPower(t, down) + fadeDb - m.sensDir(down);
        bool ok = u(rng) < 1.0 / (1.0 + exp(-margin / softDb));''', '''        double margin = rxPower(t, down) + fadeDb - m.sensDir(down);
        bool ok;
        if (phyBer && len)
        {
            const MlinkLora lo = down ? m.lora() : m.loraU();
            double snr = rxPower(t, down) + fadeDb - (-174 + 10 * log10((double)lo.bwHz) + nfDb) - implDb;
            ok = u(rng) < packetOk(lo, len, loraSer(lo.sf, snr));
        }
        else
            ok = u(rng) < 1.0 / (1.0 + exp(-margin / softDb));''')
rep('''            auto r = ch.packet(chRng, t, false, M, M.toaU(ul));''', '''            auto r = ch.packet(chRng, t, false, M, M.toaU(ul), ul);''')
rep('''            auto r = ch.packet(chRng, t, true, M, M.toa(dl));''', '''            auto r = ch.packet(chRng, t, true, M, M.toa(dl), dl);''')
rep('''        else if (a == "--kfactor") ch.kFactor = atof(nx().c_str());''', '''        else if (a == "--kfactor") ch.kFactor = atof(nx().c_str());
        else if (a == "--phy") ch.phyBer = nx() == "ber";
        else if (a == "--impl") ch.implDb = atof(nx().c_str());''')
open(p, "w", encoding="utf-8", newline="\n").write(s)
print("patched mlsim")
