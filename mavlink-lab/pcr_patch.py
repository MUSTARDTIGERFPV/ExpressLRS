"""mlsim: per-packet coding rate (--pcr THR:FASTCR). Each sender uses the fast CR (e.g. 1 = 4/5) when the last margin
its peer reported for its outgoing direction is >= THR dB, else the mode's (robust) CR. With the fast CR it packs more
bytes into the same airtime window (explicit LoRa header: the receiver needs no agreement)."""
import os
p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "emu", "mlsim.cpp")
s = open(p, encoding="utf-8").read()


def rep(old, new, count=1):
    global s
    assert s.count(old) == count, (s.count(old), old[:90])
    s = s.replace(old, new)


rep('''    std::pair<bool, double> packet(std::mt19937 &rng, double t, bool down, const Mode &m, uint32_t toaUs, uint16_t len = 0) const
    {''', '''    std::pair<bool, double> packet(std::mt19937 &rng, double t, bool down, const Mode &m, uint32_t toaUs, uint16_t len = 0,
                                   const MlinkLora *lop = nullptr) const
    {''')
rep('''            const MlinkLora lo = down ? m.lora() : m.loraU();''',
    '''            const MlinkLora lo = lop ? *lop : (down ? m.lora() : m.loraU());''')
# options
rep('''        else if (a == "--phy") ch.phyBer = nx() == "ber";''', '''        else if (a == "--phy") ch.phyBer = nx() == "ber";
        else if (a == "--pcr") { std::string s2 = nx(); sscanf(s2.c_str(), "%lf:%d", &pcrThr, &pcrFast); pcrOn = true; }''')
rep('''int main(int argc, char **argv)
{''', '''static bool pcrOn = false;
static double pcrThr = 6;
static int pcrFast = 1;

int main(int argc, char **argv)
{''')
# per-frame use
rep('''        uint16_t ul = ground.buildPacket(pkt, upLen, nowMs, (uint8_t)sendGrant);''', '''        MlinkLora loU = M.loraU();
        if (pcrOn && gKnownUp >= pcrThr && pcrFast < loU.cr)
        {
            uint32_t win = M.toaU(upLen);
            loU.cr = (uint8_t)pcrFast;
            upLen = (uint16_t)std::min<uint32_t>(M.maxPkt, mlinkMaxPayload(loU, win));
            S.pcrFastUp++;
        }
        uint16_t ul = ground.buildPacket(pkt, upLen, nowMs, (uint8_t)sendGrant);''')
rep('''            auto r = ch.packet(chRng, t, false, M, M.toaU(ul), ul);''',
    '''            auto r = ch.packet(chRng, t, false, M, mlinkToaUs(loU, ul), ul, &loU);''')
rep('''            uint16_t dl = air.buildPacket(pkt, planAnn && !M.fixedSplit ? airGrantThis : (M.fixedSplit ? grant : air.lastGrant), nowMs);
            auto r = ch.packet(chRng, t, true, M, M.toa(dl), dl);''', '''            uint16_t gD = planAnn && !M.fixedSplit ? airGrantThis : (M.fixedSplit ? grant : air.lastGrant);
            MlinkLora loD = M.lora();
            if (pcrOn && aKnownDn >= pcrThr && pcrFast < loD.cr)
            {
                uint32_t win = M.toa(gD);
                loD.cr = (uint8_t)pcrFast;
                gD = (uint16_t)std::min<uint32_t>(M.maxPkt, mlinkMaxPayload(loD, win));
                S.pcrFastDn++;
            }
            uint16_t dl = air.buildPacket(pkt, gD, nowMs);
            auto r = ch.packet(chRng, t, true, M, mlinkToaUs(loD, dl), dl, &loD);''')
# margin knowledge: the air reports its last uplink reception in each downlink; the ground reports the last downlink
rep('''        if (upOk) air.onPacket(pkt, ul, nowMs);''', '''        if (upOk) air.onPacket(pkt, ul, nowMs);
        if (upOk) aKnownDn = prevDnOk ? prevDnMargin : -99; // the uplink carries the ground's report of our last downlink''')
rep('''            if (downOk) { ground.onPacket(pkt, dl, nowMs); S.lastDown = t; }''', '''            if (downOk) { ground.onPacket(pkt, dl, nowMs); S.lastDown = t; }
            if (downOk) gKnownUp = upOk ? upMargin : -99; // the downlink carries the air's report of this uplink''')
rep('''        if (t - S.lastDown > S.maxDownGap && t > 3) S.maxDownGap = t - S.lastDown;''', '''        prevDnOk = downOk; prevDnMargin = downMargin;
        if (t - S.lastDown > S.maxDownGap && t > 3) S.maxDownGap = t - S.lastDown;''')
rep('''    std::vector<char> lqUp, lqDn; double lastUpRssi = -60, lastDnRssi = -60''',
    '''    double gKnownUp = -99, aKnownDn = -99, prevDnMargin = -99; bool prevDnOk = false;
    std::vector<char> lqUp, lqDn; double lastUpRssi = -60, lastDnRssi = -60''')
open(p, "w", encoding="utf-8", newline="\n").write(s)
print("patched")
