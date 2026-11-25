// mlsim: deterministic virtual-time simulator and scorer for MLINK (no SITL, no sockets).
//
// Runs the real MlinkEndpoint code at both ends of a modelled radio link:
//   FC model + captured stream traffic -> [air endpoint] ~~ channel ~~ [ground endpoint] <- GCS model
// and scores what a GCS user cares about: telemetry freshness and rate, command RTT/loss, param download and
// mission upload times, outages. A run of a few minutes of link time takes about a second.
//
// Channel: received power per direction (scenario, dBm) + per-packet Rician fading + Poisson interference bursts;
// packet success is a soft threshold around the PHY sensitivity. PHY: SX1280 LoRa, ToA from mlink_toa.h,
// sensitivity = -174 + 10log10(BW) + NF 6 + SNRmin(SF) + 3 dB implementation loss - coding gain(CR).
//
// Air interface: frame = uplink then downlink. split=var: ground sizes the uplink to its backlog (capped at
// upshare% of the frame when the air side is busy) and grants the rest to the downlink. split=fixed: two equal
// slots (frame = 2 slots), each packet at most maxpkt (the current firmware v1 behaviour).
// Link adaptation: a ladder of modes; the ground steps down/up by a windowed SNR-margin + loss estimate and
// announces the switch in the uplink for a few frames; a missed announcement costs a resync outage.
//
// usage: mlsim [options]   (see parseArgs)   -> one JSON result line on stdout
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>
#include <algorithm>

#include "../../src/lib/MLINK/mlink.h"
#include "../../src/lib/MLINK/mlink_toa.h"
#include "../../src/lib/MLINK/mlink_msgtable.h"

// ---------------------------------------------------------------- MAVLink helpers
static int msgIdx(uint32_t id)
{
    int lo = 0, hi = MLINK_MSG_COUNT - 1;
    while (lo <= hi)
    {
        int m = (lo + hi) / 2;
        if (MLINK_MSGS[m].msgid == id) return m;
        if (MLINK_MSGS[m].msgid < id) lo = m + 1; else hi = m - 1;
    }
    return -1;
}

struct Mav
{
    uint8_t seq = 0, sys, comp;
    Mav(uint8_t s, uint8_t c) : sys(s), comp(c) {}
    std::vector<uint8_t> frame(uint32_t msgid, const uint8_t *pl, uint8_t len)
    {
        while (len > 1 && pl[len - 1] == 0) len--; // v2 trailing-zero truncation
        std::vector<uint8_t> f(12 + len);
        f[0] = 0xFD; f[1] = len; f[2] = 0; f[3] = 0; f[4] = seq++; f[5] = sys; f[6] = comp;
        f[7] = msgid & 0xFF; f[8] = (msgid >> 8) & 0xFF; f[9] = (msgid >> 16) & 0xFF;
        memcpy(&f[10], pl, len);
        uint16_t c = MlinkMav::crc(&f[1], 9 + len);
        int i = msgIdx(msgid);
        uint8_t ex = i >= 0 ? MLINK_MSGS[i].crcExtra : 0;
        c = MlinkMav::crc(&ex, 1, c);
        f[10 + len] = c & 0xFF; f[11 + len] = c >> 8;
        return f;
    }
};
static uint32_t fMsgid(const uint8_t *f) { return f[7] | (f[8] << 8) | ((uint32_t)f[9] << 16); }
static const uint8_t *fPl(const uint8_t *f) { return f + 10; }
static uint8_t fLen(const uint8_t *f) { return f[1]; }
static uint64_t fHash(const uint8_t *f)
{
    uint64_t h = 1469598103934665603ull;
    auto mix = [&](uint8_t b) { h ^= b; h *= 1099511628211ull; };
    for (int i = 5; i < 10; i++) mix(f[i]);
    for (int i = 0; i < f[1]; i++) mix(f[10 + i]);
    return h;
}
template <typename T> static T rd(const uint8_t *p, int len, int off) { T v{}; if (off + (int)sizeof(T) <= len) memcpy(&v, p + off, sizeof(T)); else if (off < len) memcpy(&v, p + off, len - off); return v; }

// ---------------------------------------------------------------- capture replay (FC stream traffic)
struct CapFrame { double t; std::vector<uint8_t> f; };
static std::vector<CapFrame> loadCapture(const char *path)
{
    std::vector<CapFrame> out;
    FILE *fp = fopen(path, "rb");
    if (!fp) { fprintf(stderr, "cannot open %s\n", path); exit(2); }
    MlinkMav p;
    std::vector<uint8_t> chunk;
    double t;
    uint32_t n;
    while (fread(&t, 8, 1, fp) == 1 && fread(&n, 4, 1, fp) == 1)
    {
        chunk.resize(n);
        if (fread(chunk.data(), 1, n, fp) != n) break;
        p.parse(chunk.data(), n, [&](const uint8_t *f, uint16_t len) {
            if (f[0] != 0xFD) return;
            uint32_t id = fMsgid(f);
            int i = msgIdx(id);
            if (i < 0 || MLINK_MSGS[i].reliable) return; // keep periodic telemetry only; the app models make the rest
            out.push_back({t, std::vector<uint8_t>(f, f + len)});
        });
    }
    fclose(fp);
    if (!out.empty()) { double t0 = out[0].t; for (auto &c : out) c.t -= t0; }
    return out;
}

// ---------------------------------------------------------------- PHY / channel
static const double SNRMIN[13] = {0, 0, 0, 0, 0, -2.5, -5, -7.5, -10, -12.5, -15, -17.5, -20};
struct Mode
{
    int sf = 6, cr = 1; uint32_t bw = 812500; bool li = false;
    uint32_t frameUs = 24000;  // whole frame (uplink + downlink)
    uint16_t maxPkt = 66;
    bool fixedSplit = false;
    int upSlotPct = 50;        // fixed split: uplink slot share of the frame
    int usf = 0, ucr = 0; uint32_t ubw = 0; // uplink modulation if different (0 = same as the downlink)
    MlinkLora lora() const { return MlinkLora{MlinkChip::SX128x, (uint8_t)sf, bw, (uint8_t)cr, li, 12, true, false}; }
    MlinkLora loraU() const
    {
        return MlinkLora{MlinkChip::SX128x, (uint8_t)(usf ? usf : sf), ubw ? ubw : bw, (uint8_t)(ucr ? ucr : cr), li, 12, true, false};
    }
    static double sensOf(int sf_, uint32_t bw_, int cr_)
    {
        static const double cg[5] = {0, 0, 1.0, 1.5, 2.0};
        return -174 + 10 * log10((double)bw_) + 6 + SNRMIN[sf_] + 3 - cg[cr_];
    }
    double sens() const { return sensOf(sf, bw, cr); }                         // downlink
    double sensU() const { return sensOf(usf ? usf : sf, ubw ? ubw : bw, ucr ? ucr : cr); }
    double sensDir(bool down) const { return down ? sens() : sensU(); }
    double sensLink() const { return std::max(sens(), sensU()); }             // the weaker end, for adaptation
    uint32_t toa(uint16_t len) const { return mlinkToaUs(lora(), len); }      // downlink
    uint32_t toaU(uint16_t len) const { return mlinkToaUs(loraU(), len); }    // uplink
    std::string name() const
    {
        char b[96];
        snprintf(b, sizeof b, "SF%d/%dk/CR4%s%d/%uus/%uB/%s", sf, bw / 1000, li ? "LI" : "", cr + 4, frameUs, maxPkt, fixedSplit ? "fix" : "var");
        return b;
    }
};

struct Channel
{
    // scenario: uplink received power (dBm) as a function of time; downlink = uplink - asym
    std::string kind = "static";
    double p0 = -95, p1 = -115, dur = 120, asym = 6;
    double kFactor = 4.0;          // Rician K (linear); <=0 disables fading
    double intfRate = 0, intfUs = 1500; // Poisson interference bursts per second, burst length
    double softDb = 0.6;
    bool phyBer = false;            // --phy ber: SNR -> symbol errors -> per-block survival (length and CR aware)
    int liDepth = 8;                // --lidepth: long-interleaving spread (symbols between a codeword's symbols)
    double nfDb = 6, implDb = 2;    // receiver noise figure and implementation loss for --phy ber
    static double qfunc(double x) { return 0.5 * erfc(x / sqrt(2.0)); }
    // LoRa noncoherent symbol error rate in AWGN (Elshabrawy & Robert 2018)
    static double loraSer(int sf, double snrDb)
    {
        double g = pow(10.0, snrDb / 10.0);
        return qfunc(sqrt(2.0 * g * (double)(1u << sf)) - sqrt(1.386 * sf + 1.154));
    }
    // symbol-level decode of one packet: AWGN symbol errors at rate p + interference bursts, normal or long interleaving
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
    double rxPower(double t, bool down) const
    {
        double p = p0;
        if (kind == "sweep") { double ph = fmod(t, 2 * dur) / dur; p = ph < 1 ? p0 + (p1 - p0) * ph : p1 + (p0 - p1) * (ph - 1); }
        else if (kind == "ramp") { p = t < dur ? p0 + (p1 - p0) * t / dur : p1; }
        return down ? p - asym : p;
    }
    // returns {success, snr margin seen (dB, noisy)}
    std::pair<bool, double> packet(std::mt19937 &rng, double t, bool down, const Mode &m, uint32_t toaUs, uint16_t len = 0,
                                   const MlinkLora *lop = nullptr) const
    {
        std::normal_distribution<double> n(0, 1);
        std::uniform_real_distribution<double> u(0, 1);
        double fadeDb = 0;
        if (kFactor > 0)
        {
            double los = sqrt(kFactor / (kFactor + 1)), sc = sqrt(1 / (2 * (kFactor + 1)));
            double re = los + sc * n(rng), im = sc * n(rng);
            fadeDb = 10 * log10(re * re + im * im + 1e-12);
        }
        double margin = rxPower(t, down) + fadeDb - m.sensDir(down);
        bool ok;
        if (phyBer && len)
        {
            const MlinkLora lo = lop ? *lop : (down ? m.lora() : m.loraU());
            double snr = rxPower(t, down) + fadeDb - (-174 + 10 * log10((double)lo.bwHz) + nfDb) - implDb;
            ok = symbolLevel(rng, lo, len, loraSer(lo.sf, snr));
        }
        else
        {
            ok = u(rng) < 1.0 / (1.0 + exp(-margin / softDb));
            if (ok && intfRate > 0 && u(rng) < 1 - exp(-intfRate * (toaUs + intfUs) * 1e-6)) ok = false;
        }
        return {ok, margin + 0.5 * n(rng)};
    }
};

// ---------------------------------------------------------------- app models
struct Pending { uint64_t hash; double t; };
struct Stats
{
    std::vector<double> attAge, posAge, rtt;       // freshness samples (ms), command RTT (ms)
    int cmdSent = 0, cmdLost = 0;
    double paramStart = -1, paramDone = -1; int paramGot = 0, paramTotal = 0, paramRereq = 0, paramCum = 0;
    double missionStart = -1, missionDone = -1;
    uint32_t streamIn = 0, streamOut = 0;
    std::map<uint32_t, int> inBy, outBy;
    double maxDownGap = 0, lastDown = 0;
    int switches = 0, resyncs = 0; double outage = 0;
    std::vector<int> modeFrames;
    uint64_t relDropAir = 0;
    uint64_t pcrFastUp = 0, pcrFastDn = 0; // packets sent with the per-packet fast coding rate
};

static double pct(std::vector<double> v, double p)
{
    if (v.empty()) return -1;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, (size_t)(p * v.size()))];
}

static bool pcrOn = false;
static double pcrThr = 6;
static int pcrFast = 1;

int main(int argc, char **argv)
{
    // ---------------- options
    std::vector<Mode> ladder;
    Channel ch;
    std::string capPath = "../captures/mp.bin", workload = "tel:30,cmd:20,param,mission", label;
    unsigned seed = 1;
    uint32_t turnUs = 1000, guardUs = 1500; // firmware frame mode: MLINK_TURN_US, MLINK_GUARD_US
    int upShare = 50, relShare = 60, nParams = 1436, missionItems = 100, dupSpare = 0;
    bool delta = true, prioOn = true;
    // adaptation
    double adDownDb = 3, adUpDb = 9, adLqDown = 75, adHoldMs = 3000, adLqUp = 85; int adAnnounce = 8; double resyncS = 1.0;
    int startMode = 0;
    bool planAnn = false;
    // FC pacing
    double fcParamBps = 13824; // ArduPilot: 30% of baud/10 at 460800 (GCS_Param.cpp); txspace never limits (FC drains at 46 kB/s)
    int fcFlow = 0;           // 1 = FC honours the air side's RADIO_STATUS-style backpressure (see flowModel)
    uint32_t flowHi = 45056;
    // ArduPilot reaction to RADIO_STATUS (GCS_Common.cpp handle_radio_status, GCS_Param.cpp queued_param_send):
    //  txbuf <20: slowdown +60 ms, 20-49: +20 ms (cap 2000); >95: -40 ms while >200; 91-95: -20 ms (floor 0)
    //  params/FTP only while txbuf > 33; streams x4 while params are queued.
    int flowGateOn = 1; uint32_t flowLoOpt = 0;
    double apParamMult = 4;   // ArduPilot's x4 stream penalty while params are queued
    double apSlowdownMs = 0;
    int apTxbuf = 100; double apLastRs = -100;
    for (int i = 1; i < argc; i++)
    {
        std::string a = argv[i];
        auto nx = [&]() { if (i + 1 >= argc) { fprintf(stderr, "missing value for %s\n", a.c_str()); exit(2); } return std::string(argv[++i]); };
        if (a == "--mode")
        {
            Mode m; std::string s = nx(); char *save = nullptr; std::vector<char> buf(s.begin(), s.end()); buf.push_back(0);
            for (char *kv = strtok_r(buf.data(), ",", &save); kv; kv = strtok_r(nullptr, ",", &save))
            {
                char k[32]; char v[32];
                if (sscanf(kv, "%31[^=]=%31s", k, v) != 2) continue;
                std::string K = k;
                if (K == "sf") m.sf = atoi(v); else if (K == "bw") m.bw = atoi(v); else if (K == "cr") m.cr = atoi(v);
                else if (K == "li") m.li = atoi(v); else if (K == "frame") m.frameUs = atoi(v); else if (K == "maxpkt") m.maxPkt = atoi(v);
                else if (K == "split") m.fixedSplit = std::string(v) == "fixed";
                else if (K == "upslot") m.upSlotPct = atoi(v);
                else if (K == "usf") m.usf = atoi(v); else if (K == "ubw") m.ubw = atoi(v); else if (K == "ucr") m.ucr = atoi(v);
            }
            ladder.push_back(m);
        }
        else if (a == "--cap") capPath = nx();
        else if (a == "--work") workload = nx();
        else if (a == "--label") label = nx();
        else if (a == "--seed") seed = atoi(nx().c_str());
        else if (a == "--scen")
        {
            std::string s = nx(); char k[16] = {0};
            double x = 0, y = 0, z = 0;
            int n = sscanf(s.c_str(), "%15[^:]:%lf:%lf:%lf", k, &x, &y, &z);
            ch.kind = k; if (n > 1) ch.p0 = x; if (n > 2) ch.p1 = y; if (n > 3) ch.dur = z;
        }
        else if (a == "--asym") ch.asym = atof(nx().c_str());
        else if (a == "--kfactor") ch.kFactor = atof(nx().c_str());
        else if (a == "--phy") ch.phyBer = nx() == "ber";
        else if (a == "--pcr") { std::string s2 = nx(); sscanf(s2.c_str(), "%lf:%d", &pcrThr, &pcrFast); pcrOn = true; }
        else if (a == "--impl") ch.implDb = atof(nx().c_str());
        else if (a == "--lidepth") ch.liDepth = atoi(nx().c_str());
        else if (a == "--intf") { std::string s = nx(); sscanf(s.c_str(), "%lf:%lf", &ch.intfRate, &ch.intfUs); }
        else if (a == "--turn") turnUs = atoi(nx().c_str());
        else if (a == "--guard") guardUs = atoi(nx().c_str());
        else if (a == "--upshare") upShare = atoi(nx().c_str());
        else if (a == "--relshare") relShare = atoi(nx().c_str());
        else if (a == "--dup") dupSpare = atoi(nx().c_str());
        else if (a == "--delta") delta = atoi(nx().c_str());
        else if (a == "--prio") prioOn = atoi(nx().c_str());
        else if (a == "--params") nParams = atoi(nx().c_str());
        else if (a == "--adapt") { std::string s = nx(); sscanf(s.c_str(), "%lf:%lf:%lf:%lf:%d:%lf", &adDownDb, &adUpDb, &adLqDown, &adHoldMs, &adAnnounce, &adLqUp); }
        else if (a == "--resync") resyncS = atof(nx().c_str());
        else if (a == "--start") startMode = atoi(nx().c_str());
        else if (a == "--plan") planAnn = nx() == "ann";
        else if (a == "--fc-param-bps") fcParamBps = atof(nx().c_str());
        else if (a == "--fc-flow") fcFlow = atoi(nx().c_str());
        else if (a == "--flow-hi") flowHi = atoi(nx().c_str());
        else if (a == "--flow") flowGateOn = atoi(nx().c_str());
        else if (a == "--flow-lo") flowLoOpt = atoi(nx().c_str());
        else if (a == "--ap-param-mult") apParamMult = atof(nx().c_str());
        else { fprintf(stderr, "unknown option %s\n", a.c_str()); return 2; }
    }
    if (ladder.empty()) ladder.push_back(Mode{});
    std::mt19937 rng(seed), chRng(seed * 7919 + 13);
    auto cap = loadCapture(capPath.c_str());
    if (cap.empty()) { fprintf(stderr, "empty capture\n"); return 2; }
    const double capLen = cap.back().t + 0.05;
    std::map<uint32_t, double> fcNominal, fcLastEmit;
    {
        std::map<uint32_t, int> cnt;
        for (auto &cf : cap) cnt[fMsgid(cf.f.data())]++;
        for (auto &kv : cnt) fcNominal[kv.first] = capLen / kv.second;
    }

    // ---------------- endpoints
    static MlinkEndpoint ground(true), air(false);
    ground.setDelta(delta); air.setDelta(delta);
    ground.setPrio(prioOn); air.setPrio(prioOn);
    ground.pol.relSharePct = air.pol.relSharePct = relShare;
    ground.pol.dupSpare = air.pol.dupSpare = dupSpare != 0;
    air.pol.flowGate = flowGateOn; ground.pol.flowGate = false;
    air.pol.flowHi = flowHi; air.pol.flowLo = flowLoOpt ? flowLoOpt : flowHi / 2;
    // guaranteed bodies: minimum over the ladder (a segment cut in one mode must be resendable in every mode)
    auto planCaps = [&](const Mode &m, uint32_t &budget, uint16_t &upMin, uint16_t &capShared, uint16_t &grantMin) {
        if (m.fixedSplit)
        {
            uint32_t upSlot = m.frameUs * m.upSlotPct / 100, dnSlot = m.frameUs - upSlot;
            budget = upSlot - turnUs - guardUs;
            upMin = ground.headerLen() + 2;
            capShared = std::min<uint32_t>(m.maxPkt, mlinkMaxPayload(m.loraU(), budget));
            grantMin = std::min<uint32_t>(m.maxPkt, mlinkMaxPayload(m.lora(), dnSlot - turnUs - guardUs));
            return;
        }
        budget = m.frameUs - 2 * turnUs - guardUs;
        upMin = ground.headerLen() + 2;
        capShared = std::min<uint32_t>(std::max<uint32_t>(mlinkMaxPayload(m.loraU(), budget * upShare / 100), upMin), m.maxPkt);
        grantMin = std::min<uint32_t>(std::min<uint32_t>(mlinkMaxPayload(m.lora(), budget - m.toaU(capShared)), 255), m.maxPkt);
    };
    {
        uint16_t gs = 255, as = 255;
        for (auto &m : ladder)
        {
            uint32_t b; uint16_t um, cs, gm;
            planCaps(m, b, um, cs, gm);
            if (cs <= ground.headerLen() + 4 || gm <= air.headerLen() + 4) { fprintf(stderr, "mode %s: frame too short for packets\n", m.name().c_str()); return 2; }
            gs = std::min<uint16_t>(gs, cs - ground.headerLen() - 2);
            as = std::min<uint16_t>(as, gm - air.headerLen() - 2);
        }
        ground.pol.segMax = gs; air.pol.segMax = as;
    }

    // ---------------- models
    Mav fc(1, 1), gcs(255, 190);
    Stats S;
    S.modeFrames.assign(ladder.size(), 0);
    std::unordered_map<uint64_t, double> injT;   // stream frame hash -> injection time
    MlinkMav gndParse, airParse;
    double lastAtt = -1, lastPos = -1;           // inject time of the newest delivered copy
    double srcAtt = -1, srcPos = -1;             // inject time of the newest copy the FC produced
    std::vector<double> srcAttAge, srcPosAge;
    // FC
    int fcParamNext = -1; double fcParamCredit = 0; std::vector<int> fcParamQueue;
    int fcMisExpect = -1, fcMisCount = 0; double fcMisLastReq = 0;
    // GCS
    std::vector<bool> gotParam;
    double gcsParamLast = 0;
    std::map<uint32_t, double> cmdOut;            // tag -> send time
    int misAcked = 0; double gcsMisCountT = 0; int gcsMisState = 0;

    // workload phases
    struct Phase { std::string kind; double arg; };
    std::vector<Phase> phases;
    {
        std::vector<char> buf(workload.begin(), workload.end()); buf.push_back(0); char *save = nullptr;
        for (char *p = strtok_r(buf.data(), ",", &save); p; p = strtok_r(nullptr, ",", &save))
        {
            char k[16] = {0}; double v = 0; sscanf(p, "%15[^:]:%lf", k, &v); phases.push_back({k, v});
        }
    }
    size_t phase = 0; double phaseT0 = 3.0; // 3 s warm-up
    int cmdLeft = 0; double nextCmd = 0; uint32_t cmdTag = 1;
    bool mixed = false; double mixedEnd = 0;

    auto toAir = [&](const std::vector<uint8_t> &f, double t) { air.ingress(f.data(), f.size(), (uint32_t)(t * 1000)); };
    auto toGnd = [&](const std::vector<uint8_t> &f, double t) { ground.ingress(f.data(), f.size(), (uint32_t)(t * 1000)); };

    auto paramFrame = [&](int idx) {
        uint8_t p[25] = {0};
        float v = idx * 0.5f; memcpy(p, &v, 4);
        uint16_t c = nParams, ix = idx; memcpy(p + 4, &c, 2); memcpy(p + 6, &ix, 2);
        snprintf((char *)p + 8, 17, "PRM_%c%c%c_%04d", 'A' + idx % 26, 'A' + (idx / 26) % 26, 'A' + (idx / 7) % 26, idx);
        p[24] = 9;
        return fc.frame(22, p, 25);
    };
    auto gcsSendParamList = [&](double t) {
        uint8_t p[2] = {1, 1}; toGnd(gcs.frame(21, p, 2), t);
        gotParam.assign(nParams, false); S.paramGot = 0; S.paramStart = t; S.paramDone = -1; gcsParamLast = t; S.paramTotal = nParams;
    };
    auto gcsSendMissionCount = [&](double t) {
        uint8_t p[9] = {0}; uint16_t c = missionItems; memcpy(p, &c, 2); p[2] = 1; p[3] = 1;
        toGnd(gcs.frame(44, p, 9), t); gcsMisCountT = t; gcsMisState = 1;
    };

    // FC: handle frames arriving from the GCS (air egress)
    auto fcOnFrame = [&](const uint8_t *f, double t) {
        uint32_t id = fMsgid(f); const uint8_t *pl = fPl(f); int len = fLen(f);
        if (id == 109)
        { // ArduPilot handle_radio_status
            uint8_t tx = len > 6 ? pl[6] : 0;
            apTxbuf = tx; apLastRs = t;
            if (tx < 20) { if (apSlowdownMs < 2000) apSlowdownMs += 60; }
            else if (tx < 50) { if (apSlowdownMs < 2000) apSlowdownMs += 20; }
            else if (tx > 95) { if (apSlowdownMs > 200) apSlowdownMs -= 40; }
            else if (tx > 90) { apSlowdownMs = std::max(0.0, apSlowdownMs - 20); }
            return;
        }
        if (id == 21) { fcParamQueue.clear(); for (int i = 0; i < nParams; i++) fcParamQueue.push_back(i); fcParamNext = 0; }
        else if (id == 20) { int16_t ix = rd<int16_t>(pl, len, 0); if (ix >= 0 && ix < nParams) fcParamQueue.push_back(ix); if (fcParamNext < 0) fcParamNext = 0; }
        else if (id == 76)
        {
            float tag = rd<float>(pl, len, 24); uint16_t cmd = rd<uint16_t>(pl, len, 28);
            uint8_t p[10] = {0}; memcpy(p, &cmd, 2); p[2] = 0; int32_t t32 = (int32_t)tag; memcpy(p + 4, &t32, 4); p[8] = 255; p[9] = 190;
            toAir(fc.frame(77, p, 10), t);
        }
        else if (id == 44)
        {
            fcMisCount = rd<uint16_t>(pl, len, 0); fcMisExpect = 0; fcMisLastReq = t;
            uint8_t p[5] = {0, 0, 255, 190, 0}; toAir(fc.frame(51, p, 5), t);
        }
        else if (id == 73 && fcMisExpect >= 0)
        {
            uint16_t seq = rd<uint16_t>(pl, len, 32);
            if (seq == fcMisExpect)
            {
                fcMisExpect++; fcMisLastReq = t;
                if (fcMisExpect >= fcMisCount) { uint8_t p[4] = {255, 190, 0, 0}; toAir(fc.frame(47, p, 4), t); fcMisExpect = -1; }
                else { uint8_t p[5] = {0}; uint16_t s = fcMisExpect; memcpy(p, &s, 2); p[2] = 255; p[3] = 190; toAir(fc.frame(51, p, 5), t); }
            }
        }
    };
    // GCS: handle frames arriving from the FC (ground egress)
    auto gcsOnFrame = [&](const uint8_t *f, double t) {
        uint32_t id = fMsgid(f); const uint8_t *pl = fPl(f); int len = fLen(f);
        int mi = msgIdx(id);
        if (mi >= 0 && !MLINK_MSGS[mi].reliable)
        {
            auto it = injT.find(fHash(f));
            S.streamOut++; S.outBy[id]++;
            if (it != injT.end())
            {
                if (id == 30) lastAtt = std::max(lastAtt, it->second);
                if (id == 33) lastPos = std::max(lastPos, it->second);
            }
            return;
        }
        if (id == 22 && S.paramStart >= 0 && S.paramDone < 0)
        {
            uint16_t ix = rd<uint16_t>(pl, len, 6);
            if (ix < gotParam.size() && !gotParam[ix]) { gotParam[ix] = true; S.paramGot++; S.paramCum++; gcsParamLast = t; }
            if (S.paramGot == nParams) S.paramDone = t;
        }
        else if (id == 77)
        {
            int32_t tag = rd<int32_t>(pl, len, 4);
            auto it = cmdOut.find(tag);
            if (it != cmdOut.end()) { double r = (t - it->second) * 1000; if (r > 3000) S.cmdLost++; else S.rtt.push_back(r); cmdOut.erase(it); }
        }
        else if (id == 51 && gcsMisState == 1)
        {
            uint16_t seq = rd<uint16_t>(pl, len, 0);
            uint8_t p[38] = {0}; memcpy(p + 32, &seq, 2); uint16_t cmd = 16; memcpy(p + 34, &cmd, 2); p[36] = 1; p[37] = 1;
            int32_t lat = 473977418 + seq * 100; memcpy(p + 16, &lat, 4);
            float z = 40; memcpy(p + 24, &z, 4);
            toGnd(gcs.frame(73, p, 38), t); gcsMisCountT = t;
        }
        else if (id == 47 && gcsMisState == 1) { S.missionDone = t; gcsMisState = 2; misAcked++; }
    };

    // ---------------- main loop (virtual time)
    size_t capI = 0; double capBase = 0;
    int cur = std::min<int>(startMode, ladder.size() - 1);
    int airMode = cur;
    double t = 0, end = 1e9;
    uint32_t frame = 0;
    // adaptation state
    double gKnownUp = -99, aKnownDn = -99, prevDnMargin = -99; bool prevDnOk = false;
    std::vector<char> lqUp, lqDn; double lastUpRssi = -60, lastDnRssi = -60, nextEval = 0, holdUntil = 0; int badCnt = 0, goodCnt = 0;
    int pendSwitch = -1; int annLeft = 0;
    bool airGotAnn = false; double resyncUntil = -1;
    uint8_t pkt[300];
    uint16_t annUp = 0, annGrant = 0, airAnnGrant = 0, airGrantThis = 0; bool annValid = false, airHasAnn = false;
    double nextHb = 0;
    // flow control: air side tells the FC how full it is (models RADIO_STATUS txbuf); FC pauses bulk when high
    (void)fcFlow;
    auto fcCanSendBulk = [&]() { return (t - apLastRs > 5 || apTxbuf > 33) && (!fcFlow || air.relBacklog() < flowHi); }; // AP: stale report = no gate


    while (t < end)
    {
        const Mode &M = ladder[cur];
        const double dt = M.frameUs * 1e-6;
        // ---- workload control
        if (phase < phases.size() && t >= phaseT0)
        {
            Phase &P = phases[phase];
            auto next = [&]() { phase++; phaseT0 = t + 0.5; };
            if (P.kind == "tel") { if (t >= phaseT0 + P.arg) next(); }
            else if (P.kind == "cmd")
            {
                if (cmdLeft == 0 && S.cmdSent == 0) { cmdLeft = (int)P.arg; nextCmd = t; }
                if (cmdLeft > 0 && t >= nextCmd)
                {
                    uint8_t p[33] = {0}; float tg = (float)cmdTag; memcpy(p + 24, &tg, 4); uint16_t c = 511; memcpy(p + 28, &c, 2); p[30] = 1; p[31] = 1;
                    toGnd(gcs.frame(76, p, 33), t); cmdOut[cmdTag++] = t; S.cmdSent++; cmdLeft--; nextCmd = t + 0.5;
                }
                if (cmdLeft == 0 && (cmdOut.empty() || t > nextCmd + 3)) { S.cmdLost += cmdOut.size(); cmdOut.clear(); next(); }
            }
            else if (P.kind == "param")
            {
                if (S.paramStart < 0) gcsSendParamList(t);
                if (S.paramDone >= 0 || t - S.paramStart > 120) next();
                else if (t - gcsParamLast > 1.5)
                { // MP-like: re-request up to 20 missing
                    int n = 0;
                    for (int i = 0; i < nParams && n < 20; i++)
                        if (!gotParam[i]) { uint8_t p[20] = {0}; int16_t ix = i; memcpy(p, &ix, 2); p[2] = 1; p[3] = 1; toGnd(gcs.frame(20, p, 20), t); n++; S.paramRereq++; }
                    gcsParamLast = t;
                }
            }
            else if (P.kind == "mission")
            {
                if (gcsMisState == 0) { gcsSendMissionCount(t); S.missionStart = t; }
                else if (gcsMisState == 1 && t - gcsMisCountT > 2.0) gcsSendMissionCount(t); // GCS timeout: restart
                if (gcsMisState == 2 || t - S.missionStart > 60) next();
            }
            else if (P.kind == "mixed")
            { // range sweeps: commands every second for P.arg seconds + a param download restarted whenever done
                if (!mixed) { mixed = true; mixedEnd = t + P.arg; nextCmd = t; gcsSendParamList(t); }
                if (t >= nextCmd)
                {
                    uint8_t p[33] = {0}; float tg = (float)cmdTag; memcpy(p + 24, &tg, 4); uint16_t c = 511; memcpy(p + 28, &c, 2); p[30] = 1; p[31] = 1;
                    toGnd(gcs.frame(76, p, 33), t); cmdOut[cmdTag++] = t; S.cmdSent++; nextCmd = t + 1.0;
                }
                for (auto it = cmdOut.begin(); it != cmdOut.end();) if (t - it->second > 3) { S.cmdLost++; it = cmdOut.erase(it); } else ++it;
                if (S.paramDone >= 0) gcsSendParamList(t); // keep the bulk lane busy
                else if (t - gcsParamLast > 1.5)
                {
                    int n = 0;
                    for (int i = 0; i < nParams && n < 20; i++)
                        if (!gotParam[i]) { uint8_t p[20] = {0}; int16_t ix = i; memcpy(p, &ix, 2); p[2] = 1; p[3] = 1; toGnd(gcs.frame(20, p, 20), t); n++; S.paramRereq++; }
                    gcsParamLast = t;
                }
                if (t >= mixedEnd) next();
            }
            else next();
        }
        if (phase >= phases.size() && end > t + 1) end = t + 0.5;

        // ---- FC: replay captured streams
        while (true)
        {
            const CapFrame &c = cap[capI];
            double ct = capBase + c.t;
            if (ct > t) break;
            std::vector<uint8_t> f = c.f;
            uint32_t mid = fMsgid(f.data());
            // ArduPilot stream scheduling: interval + stream_slowdown_ms, x4 while params are being sent
            {
                double &last = fcLastEmit[mid];
                double nominal = fcNominal.count(mid) ? fcNominal[mid] : 0;
                double need = (nominal + apSlowdownMs * 1e-3) * (fcParamQueue.empty() ? 1 : apParamMult) - nominal * 0.5;
                if (last > 0 && t - last < need) { if (++capI >= cap.size()) { capI = 0; capBase += capLen; } continue; }
                last = t;
            }
            injT[fHash(f.data())] = t; // a later identical copy just refreshes the time, which is what freshness wants
            uint32_t id = mid;
            if (id == 30) srcAtt = t;
            if (id == 33) srcPos = t;
            S.streamIn++; S.inBy[id]++;
            toAir(f, t);
            if (++capI >= cap.size()) { capI = 0; capBase += capLen; }
        }
        // ---- air side -> FC: the endpoint's own flow gate (RADIO_STATUS frames, parsed by the FC model)
        air.flowTick((uint32_t)(t * 1000));
        // ---- FC: paced bulk (params)
        fcParamCredit = std::min(fcParamCredit + fcParamBps * dt, 600.0);
        while (!fcParamQueue.empty() && fcParamCredit >= 37 && fcCanSendBulk())
        {
            int ix = fcParamQueue.front(); fcParamQueue.erase(fcParamQueue.begin());
            auto f = paramFrame(ix); fcParamCredit -= f.size(); toAir(f, t);
        }
        if (fcMisExpect >= 0 && t - fcMisLastReq > 1.0)
        { uint8_t p[5] = {0}; uint16_t s = fcMisExpect; memcpy(p, &s, 2); p[2] = 255; p[3] = 190; toAir(fc.frame(51, p, 5), t); fcMisLastReq = t; }
        // ---- GCS heartbeat
        if (t >= nextHb) { uint8_t p[9] = {0, 0, 0, 0, 6, 8, 0, 0, 3}; toGnd(gcs.frame(0, p, 9), t); nextHb = t + 1; }

        // ---- radio frame
        frame++;
        S.modeFrames[cur]++;
        const uint32_t nowMs = (uint32_t)(t * 1000);
        uint32_t budget; uint16_t upMin, capShared, grantMin;
        planCaps(M, budget, upMin, capShared, grantMin);
        uint16_t upLen, grant;
        if (M.fixedSplit) { upLen = capShared; grant = grantMin; }
        else
        {
            uint32_t own = ground.backlogBytes(), peer = ground.peerBacklog;
            upLen = upMin;
            if (own)
            {
                uint32_t want = upMin + own + 3 * (own / 200 + 1);
                uint32_t capU = peer ? capShared : std::min<uint32_t>(M.maxPkt, mlinkMaxPayload(M.loraU(), budget - M.toa(air.headerLen() + 2)));
                upLen = (uint16_t)std::min<uint32_t>(want, std::max<uint32_t>(capU, upMin));
            }
            grant = std::min<uint32_t>(std::min<uint32_t>(mlinkMaxPayload(M.lora(), budget > M.toaU(upLen) ? budget - M.toaU(upLen) : 0), 255), M.maxPkt);
        }
        bool inResync = t < resyncUntil;
        // plan=ann: the uplink of frame k announces the grant for frame k+1 and the ground obeys last frame's plan,
        // so the air side knows its slot even when this frame's uplink is lost (timer-scheduled downlink in firmware).
        // An air side that missed the announcement falls back to the smallest grant (latest, safest slot).
        uint16_t sendGrant = grant;
        if (planAnn && !M.fixedSplit)
        {
            uint16_t gDef = std::min<uint32_t>(std::min<uint32_t>(mlinkMaxPayload(M.lora(), budget > M.toaU(M.maxPkt) ? budget - M.toaU(M.maxPkt) : 0), 255), M.maxPkt);
            if (gDef < air.headerLen() + 3) gDef = air.headerLen() + 3;
            uint16_t thisUp = annUp ? annUp : M.maxPkt, thisGrant = annGrant ? annGrant : gDef;
            if (!annValid) { thisUp = std::min<uint16_t>(thisUp, upLen); }
            annUp = upLen; annGrant = grant; annValid = true;  // plan for the next frame, sent in this uplink
            upLen = thisUp; sendGrant = grant; grant = thisGrant;
            airGrantThis = airHasAnn ? airAnnGrant : gDef;
        }
        MlinkLora loU = M.loraU();
        if (pcrOn && gKnownUp >= pcrThr && pcrFast < loU.cr)
        {
            uint32_t win = M.toaU(upLen);
            loU.cr = (uint8_t)pcrFast;
            upLen = (uint16_t)std::min<uint32_t>(M.maxPkt, mlinkMaxPayload(loU, win));
            S.pcrFastUp++;
        }
        uint16_t ul = ground.buildPacket(pkt, upLen, nowMs, (uint8_t)sendGrant);
        // adaptation announcement rides in the uplink (modelled out of band: an extra byte's worth)
        bool upOk = false, downOk = false;
        double upMargin = 0, downMargin = 0;
        if (!inResync && airMode == cur)
        {
            auto r = ch.packet(chRng, t, false, M, mlinkToaUs(loU, ul), ul, &loU);
            upOk = r.first; upMargin = r.second;
        }
        if (upOk && annLeft > 0) airGotAnn = true;
        if (upOk) air.onPacket(pkt, ul, nowMs);
        if (upOk) aKnownDn = prevDnOk ? prevDnMargin : -99; // the uplink carries the ground's report of our last downlink
        // the air side transmits in its slot whether or not it heard this uplink when the slot is timer-scheduled
        // (fixed split: as the current firmware; plan=ann: slot known from the previous frame)
        const bool slotKnown = M.fixedSplit || planAnn;
        if (planAnn && !M.fixedSplit) { airHasAnn = upOk; airAnnGrant = upOk ? air.lastGrant : 0; }
        if (!inResync && airMode == cur && (upOk || slotKnown))
        {
            uint16_t gD = planAnn && !M.fixedSplit ? airGrantThis : (M.fixedSplit ? grant : air.lastGrant);
            MlinkLora loD = M.lora();
            if (pcrOn && aKnownDn >= pcrThr && pcrFast < loD.cr)
            {
                uint32_t win = M.toa(gD);
                loD.cr = (uint8_t)pcrFast;
                gD = (uint16_t)std::min<uint32_t>(M.maxPkt, mlinkMaxPayload(loD, win));
                S.pcrFastDn++;
            }
            uint16_t dl = air.buildPacket(pkt, gD, nowMs);
            auto r = ch.packet(chRng, t, true, M, mlinkToaUs(loD, dl), dl, &loD);
            downOk = r.first; downMargin = r.second;
            if (downOk) { ground.onPacket(pkt, dl, nowMs); S.lastDown = t; }
            if (downOk) gKnownUp = upOk ? upMargin : -99; // the downlink carries the air's report of this uplink
        }
        prevDnOk = downOk; prevDnMargin = downMargin;
        if (t - S.lastDown > S.maxDownGap && t > 3) S.maxDownGap = t - S.lastDown;
        if (!upOk || !downOk) S.outage += 0; // reserved
        // ---- link adaptation, as the firmware's mlinkAutoRate(): every 100 ms, margin = min(last uplink RSSI, last
        // downlink RSSI) - sensitivity(rate); LQ = min of both over the last 100 frames. Down: LQ < lqDown or margin <
        // down, 3 evaluations in a row. Up: the faster rate would keep >= up dB margin and LQ >= 95, 20 evaluations
        // in a row, not within hold ms of the last switch. A switch is announced for adAnnounce frames.
        if (ladder.size() > 1 && !inResync)
        {
            if (upOk) lastUpRssi = upMargin + M.sensU(); // margin + sens = RSSI incl. fade
            if (downOk) lastDnRssi = downMargin + M.sens();
            lqUp.push_back(upOk); lqDn.push_back(downOk);
            if (lqUp.size() > 100) { lqUp.erase(lqUp.begin()); lqDn.erase(lqDn.begin()); }
            if (annLeft > 0)
            {
                annLeft--;
                if (annLeft == 0)
                { // switch time
                    cur = pendSwitch; S.switches++;
                    if (airGotAnn) airMode = cur;
                    else { S.resyncs++; resyncUntil = t + resyncS; airMode = cur; } // air missed it: lost until it rescans
                    airGotAnn = false; holdUntil = t + adHoldMs / 1000.0; badCnt = goodCnt = 0;
                }
            }
            else if (t >= nextEval)
            {
                nextEval = t + 0.1;
                int okU = 0, okD = 0; for (size_t i = 0; i < lqUp.size(); i++) { okU += lqUp[i]; okD += lqDn[i]; }
                double lq = 100.0 * std::min(okU, okD) / std::max<size_t>(1, lqUp.size());
                // per direction: each end's RSSI against the sensitivity of the modulation it receives
                double margin = std::min(lastUpRssi - ladder[cur].sensU(), lastDnRssi - ladder[cur].sens());
                int target = -1;
                if ((lq < adLqDown || margin < adDownDb) && cur + 1 < (int)ladder.size())
                { goodCnt = 0; if (++badCnt >= 3) target = cur + 1; }
                else
                {
                    badCnt = 0;
                    double mUp = cur > 0 ? std::min(lastUpRssi - ladder[cur - 1].sensU(), lastDnRssi - ladder[cur - 1].sens()) : -99;
                    if (cur > 0 && lq >= adLqUp && mUp >= adUpDb && t >= holdUntil) { if (++goodCnt >= 20) target = cur - 1; }
                    else goodCnt = 0;
                }
                if (target >= 0) { pendSwitch = target; annLeft = adAnnounce; airGotAnn = false; badCnt = goodCnt = 0; }
            }
        }
        else if (inResync && t + dt >= resyncUntil) { /* resync ends next frame */ }

        // ---- deliver egress to the app models
        uint8_t buf[4096]; uint16_t n;
        while ((n = air.egressRead(buf, sizeof buf)) > 0) airParse.parse(buf, n, [&](const uint8_t *f, uint16_t) { fcOnFrame(f, t); });
        while ((n = ground.egressRead(buf, sizeof buf)) > 0) gndParse.parse(buf, n, [&](const uint8_t *f, uint16_t) { gcsOnFrame(f, t); });
        // ---- freshness sampling during telemetry-heavy phases (every frame)
        if (t > 3 && srcAtt >= 0)
        {
            srcAttAge.push_back((t - srcAtt) * 1000);
            S.attAge.push_back(lastAtt >= 0 ? (t - lastAtt) * 1000 : 5000);
        }
        if (t > 3 && srcPos >= 0)
        {
            srcPosAge.push_back((t - srcPos) * 1000);
            S.posAge.push_back(lastPos >= 0 ? (t - lastPos) * 1000 : 5000);
        }
        if (getenv("MLSIM_TRACE") && (int)(t + dt) != (int)t)
            fprintf(stderr, "t=%3d ph=%zu att_out=%d att_in=%d relBl air=%u gnd=%u strPend=%u slow=%.0f txbuf=%d fcQ=%zu lastAttAge=%.0f\n", (int)t, phase,
                    S.outBy[30], S.inBy[30], air.relBacklog(), ground.relBacklog(), air.backlogBytes() - air.relBacklog(), apSlowdownMs, apTxbuf,
                    fcParamQueue.size(), lastAtt >= 0 ? (t - lastAtt) * 1000 : -1);
        t += dt;
    }
    S.relDropAir = air.st.relDropFull;
    if (getenv("MLSIM_SLOTS"))
        fprintf(stderr, "slots air=%u gnd=%u evicted air=%u gnd=%u rec air=%u gnd=%u\n", air.st.strSlotsHi, ground.st.strSlotsHi, air.st.strEvicted, ground.st.strEvicted, air.st.strRecHi, ground.st.strRecHi);

    // ---------------- result
    auto rate = [&](uint32_t id) { double dur = t - 3; return dur > 0 ? S.outBy[id] / dur : 0; };
    auto inRate = [&](uint32_t id) { double dur = t - 3; return dur > 0 ? S.inBy[id] / dur : 0; };
    printf("{\"label\":\"%s\",\"mode0\":\"%s\",\"modes\":%zu,\"scen\":\"%s:%.1f:%.1f:%.0f\",\"asym\":%.1f,\"seed\":%u,\"simS\":%.1f,",
           label.c_str(), ladder[0].name().c_str(), ladder.size(), ch.kind.c_str(), ch.p0, ch.p1, ch.dur, ch.asym, seed, t);
    printf("\"att_hz\":%.2f,\"att_src_hz\":%.2f,\"pos_hz\":%.2f,\"pos_src_hz\":%.2f,\"stream_frac\":%.3f,",
           rate(30), inRate(30), rate(33), inRate(33), S.streamIn ? (double)S.streamOut / S.streamIn : 0);
    auto mean = [](const std::vector<double> &v) { double s = 0; for (double x : v) s += std::min(x, 20000.0); return v.empty() ? -1.0 : s / v.size(); };
    printf("\"att_age_p50\":%.0f,\"att_age_p95\":%.0f,\"att_src_p95\":%.0f,\"pos_age_p50\":%.0f,\"pos_age_p95\":%.0f,\"att_age_mean\":%.0f,",
           pct(S.attAge, .5), pct(S.attAge, .95), pct(srcAttAge, .95), pct(S.posAge, .5), pct(S.posAge, .95), mean(S.attAge));
    printf("\"cmd_sent\":%d,\"cmd_lost\":%d,\"rtt_p50\":%.0f,\"rtt_p95\":%.0f,", S.cmdSent, S.cmdLost, pct(S.rtt, .5), pct(S.rtt, .95));
    printf("\"param_cum\":%d,\"param_got\":%d,\"param_total\":%d,\"param_s\":%.1f,\"param_rereq\":%d,", S.paramCum, S.paramGot, S.paramTotal,
           S.paramStart < 0 ? -1.0 : (S.paramDone >= 0 ? S.paramDone - S.paramStart : -1.0), S.paramRereq);
    printf("\"mission_s\":%.1f,\"mission_ok\":%s,", S.missionStart < 0 ? -1.0 : (S.missionDone >= 0 ? S.missionDone - S.missionStart : -1.0),
           S.missionDone >= 0 ? "true" : "false");
    printf("\"max_down_gap\":%.2f,\"switches\":%d,\"resyncs\":%d,\"rel_drop_air\":%llu,\"retx_air\":%u,\"retx_gnd\":%u,",
           S.maxDownGap, S.switches, S.resyncs, (unsigned long long)S.relDropAir, air.st.segRetx, ground.st.segRetx);
    printf("\"mode_frac\":[");
    uint32_t tot = 0; for (int x : S.modeFrames) tot += x;
    for (size_t i = 0; i < S.modeFrames.size(); i++) printf("%s%.3f", i ? "," : "", tot ? (double)S.modeFrames[i] / tot : 0);
    printf("],\"pcr_up\":%llu,\"pcr_dn\":%llu,\"sens0\":%.1f}\n", (unsigned long long)S.pcrFastUp, (unsigned long long)S.pcrFastDn,
           ladder[0].sens());
    return 0;
}
