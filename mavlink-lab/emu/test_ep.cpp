// Endpoint-level stress: real SITL capture bytes on BOTH ends through ground/air MlinkEndpoints with random loss.
// Checks: every reliable frame (both lanes) arrives exactly once, in order, bit-exact apart from seq/CRC; no stall.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <new>
#include <random>
#include <vector>
#include "../../src/lib/MLINK/mlink.h"
#include "../../src/lib/MLINK/mlink_msgtable.h"

static std::vector<uint8_t> loadCapture(const char *path)
{
    std::vector<uint8_t> out;
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(1); }
    for (;;)
    {
        double t; uint32_t n;
        if (fread(&t, 8, 1, f) != 1 || fread(&n, 4, 1, f) != 1) break;
        size_t o = out.size();
        out.resize(o + n);
        if (fread(out.data() + o, 1, n, f) != n) break;
    }
    fclose(f);
    return out;
}

// split a byte stream into frames and keep the reliable ones' (msgid, payload) as the expected sequence
struct Frame { uint32_t msgid; std::vector<uint8_t> payload; };
static int msgIndexT(uint32_t id) { for (int i = 0; i < MLINK_MSG_COUNT; i++) if (MLINK_MSGS[i].msgid == id) return i; return -1; }
static void frames(const std::vector<uint8_t> &b, std::vector<Frame> &rel, bool onlyReliable)
{
    MlinkMav m;
    m.parse(b.data(), b.size(), [&](const uint8_t *f, uint16_t len) {
        if (f[0] != 0xFD || (f[2] & 1)) return;
        uint32_t id = f[7] | (f[8] << 8) | ((uint32_t)f[9] << 16);
        int i = msgIndexT(id);
        if (i < 0 || !MlinkMav::checkCrc(f, len, MLINK_MSGS[i].crcExtra)) return;
        if (onlyReliable && !MLINK_MSGS[i].reliable) return;
        rel.push_back({id, std::vector<uint8_t>(f + 10, f + 10 + f[1])});
    });
}

static bool sameReliable(const std::vector<Frame> &a, const std::vector<Frame> &b, const char *dir)
{
    // per lane order is guaranteed; across lanes it is not. compare each lane separately.
    for (int lane = 1; lane <= 2; lane++)
    {
        std::vector<const Frame *> x, y;
        for (auto &f : a) if (MLINK_MSGS[msgIndexT(f.msgid)].reliable == lane) x.push_back(&f);
        for (auto &f : b) if (MLINK_MSGS[msgIndexT(f.msgid)].reliable == lane) y.push_back(&f);
        if (x.size() != y.size()) { printf("%s lane %d: sent %zu reliable frames, got %zu\n", dir, lane, x.size(), y.size()); return false; }
        for (size_t i = 0; i < x.size(); i++)
            if (x[i]->msgid != y[i]->msgid || x[i]->payload != y[i]->payload) { printf("%s lane %d: mismatch at %zu\n", dir, lane, i); return false; }
    }
    return true;
}

int main(int argc, char **argv)
{
    double loss = atof(argv[1]);
    unsigned seed = atoi(argv[2]);
    auto airIn = loadCapture(argv[3]), gndIn = loadCapture(argv[4]);
    // argv[5] "var": the uplink/downlink split moves every frame (like the asymmetric frame) and the air serial side
    // drains slowly, so segments cut for a big packet must still be retransmittable in a small one and the
    // receiver's held segments must drain once the consumer catches up. "var0" = same without segMax (expect STALL).
    const std::string mode = argc > 5 ? argv[5] : "";
    const bool var = mode.rfind("var", 0) == 0;
    // "fw": the air answers every frame even when it missed the uplink (firmware frame mode)
    // "reboot": the air endpoint restarts from zero mid-run (RX reboot); streams must recover via the delta reset request
    const bool fwMode = mode.find("fw") != std::string::npos, reboot = mode.find("reboot") != std::string::npos;
    // "speed": multi-radio speed mode, two packets (A, B) per slot each way
    const bool speed = mode.find("speed") != std::string::npos;
    // "sess": per-boot session bytes on both ends (as the firmware runs); with "reboot" the restarted air end draws a
    // new session, or with "same" the old one again (the 1-in-255 case). The reliable lanes must then recover on
    // their own: nothing stalls and nothing corrupt comes out of either end.
    const bool sess = mode.find("sess") != std::string::npos, sameSess = mode.find("same") != std::string::npos;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    static MlinkEndpoint gnd(true), air(false);
    if (sess)
    {
        gnd.setSession(0x11);
        air.setSession(0x22);
    }
    if (mode == "var")
    {
        gnd.pol.segMax = 40 - gnd.headerLen() - 2; // smallest uplink 40 B
        air.pol.segMax = 44 - air.headerLen() - 2;  // smallest grant 110 - 66 = 44 B
    }
    std::vector<uint8_t> airOut, gndOut;
    size_t ai = 0, gi = 0;
    uint8_t pkt[300], buf[4096];
    uint32_t lastChange = 0; size_t lastTotal = 0; uint32_t lastRel = 0, lastRelChange = 0;
    size_t rebootAirOut = 0, rebootGndOut = 0;
    for (uint32_t frame = 1; frame < 400000; frame++)
    {
        uint32_t now = frame * 30;
        if (reboot && frame == (getenv("REBOOT_AT") ? (uint32_t)atoi(getenv("REBOOT_AT")) : (sess ? 600u : 3000u)))
        {
            air.~MlinkEndpoint();
            // volatile: GCC drops a plain memset before placement new as a dead store (lifetime DSE), and the
            // "rebooted" endpoint then kept the old window (the firmware gets zeroed memory from calloc)
            for (volatile uint8_t *z = (volatile uint8_t *)(void *)&air, *e = z + sizeof(air); z < e; z++)
                *z = 0;
            new (&air) MlinkEndpoint(false);
            if (sess)
                air.setSession(sameSess ? 0x22 : 0x33);
            rebootAirOut = airOut.size();
            rebootGndOut = gndOut.size();
        }
        // feed ~60 B/frame each way (2 kB/s) so the link is saturated but the reliable queues are not overrun
        size_t k = std::min<size_t>(60, airIn.size() - ai);
        air.ingress(airIn.data() + ai, k, now); ai += k;
        k = std::min<size_t>(30, gndIn.size() - gi);
        gnd.ingress(gndIn.data() + gi, k, now); gi += k;

        // phases longer than the stall detector: a split that stays small for a while is what starved retransmissions
        // short small-uplink phase (big grant: the air cuts big segments), then a long big-uplink phase (small grant)
        uint16_t upLen = !var ? 66 : (frame % 5300 < 300) ? (uint16_t)(40 + rng() % 9) : (uint16_t)(56 + rng() % 11);
        if (speed)
        {
            // multi-radio speed: A and B in every slot, each lost on its own, delivered in either order
            uint8_t pa[300], pb[300];
            uint16_t la = gnd.buildPacket(pa, 66, now, 66, 0), lb = gnd.buildPacket(pb, 66, now, 66, 1);
            bool ga = u(rng) >= loss, gb = u(rng) >= loss, swap = rng() & 1;
            if (swap) { if (gb) air.onPacket(pb, lb, now, 1); if (ga) air.onPacket(pa, la, now, 0); }
            else { if (ga) air.onPacket(pa, la, now, 0); if (gb) air.onPacket(pb, lb, now, 1); }
            la = air.buildPacket(pa, 66, now, 0, 0); lb = air.buildPacket(pb, 66, now, 0, 1);
            ga = u(rng) >= loss; gb = u(rng) >= loss; swap = rng() & 1;
            if (swap) { if (gb) gnd.onPacket(pb, lb, now, 1); if (ga) gnd.onPacket(pa, la, now, 0); }
            else { if (ga) gnd.onPacket(pa, la, now, 0); if (gb) gnd.onPacket(pb, lb, now, 1); }
            goto drain;
        }
        {
        uint16_t ul = gnd.buildPacket(pkt, upLen, now, var ? 110 - upLen : 66);
        if (getenv("DUMP") && frame < 4)
        {
            printf("frame %u uplink %u B:", frame, ul);
            for (int i = 0; i < ul; i++) printf(" %02x", pkt[i]);
            printf("\n");
        }
        if (u(rng) >= loss)
        {
            air.onPacket(pkt, ul, now);
            if (getenv("DUMP") && frame < 4) printf("  air egress after: %u B\n", air.egressAvail());
            uint16_t dl = air.buildPacket(pkt, air.lastGrant, now);
            if (u(rng) >= loss) gnd.onPacket(pkt, dl, now);
        }
        else if (fwMode)
        {
            uint16_t dl = air.buildPacket(pkt, 66, now);
            if (u(rng) >= loss) gnd.onPacket(pkt, dl, now);
        }
        }
    drain:
        uint16_t n;
        if (var)
        {
            if (frame % 4 == 0) // slow FC side: 120 B every 4 frames (1 kB/s)
                if ((n = air.egressRead(buf, 120)) > 0) airOut.insert(airOut.end(), buf, buf + n);
        }
        else
            while ((n = air.egressRead(buf, sizeof(buf))) > 0) airOut.insert(airOut.end(), buf, buf + n);
        while ((n = gnd.egressRead(buf, sizeof(buf))) > 0) gndOut.insert(gndOut.end(), buf, buf + n);
        size_t total = airOut.size() + gndOut.size();
        if (total != lastTotal) { lastTotal = total; lastChange = frame; }
        // reliable lanes must keep moving on their own: streams flowing must not hide a stuck window
        uint32_t relDone = air.st.relBytesOut + gnd.st.relBytesOut;
        if (relDone != lastRel || (air.relBacklog() == 0 && gnd.relBacklog() == 0)) { lastRel = relDone; lastRelChange = frame; }
        if (frame - lastRelChange > 1500)
        {
            printf("STALL(reliable) frame %u: air relBacklog %u gnd relBacklog %u, no reliable delivery for 1500 frames\n", frame,
                   air.relBacklog(), gnd.relBacklog());
            return 1;
        }
        if (var && frame - lastChange > 100 && air.egressAvail())
            lastChange = frame; // slow consumer still has bytes to read: not a stall
        bool done = ai == airIn.size() && gi == gndIn.size() && air.egressAvail() == 0 && air.relBacklog() == 0 && gnd.relBacklog() == 0;
        if (done) break;
        if (frame - lastChange > 3000)
        {
            printf("STALL frame %u: air relBacklog %u gnd relBacklog %u, air in %zu/%zu gnd in %zu/%zu\n", frame, air.relBacklog(),
                   gnd.relBacklog(), ai, airIn.size(), gi, gndIn.size());
            printf("  air st: segSent %u retx %u dup %u relIn %u relOut %u relDropFull %u | gnd st: segSent %u retx %u dup %u relIn %u relOut %u\n",
                   air.st.segSent, air.st.segRetx, air.st.segDupRx, air.st.relBytesIn, air.st.relBytesOut, air.st.relDropFull,
                   gnd.st.segSent, gnd.st.segRetx, gnd.st.segDupRx, gnd.st.relBytesIn, gnd.st.relBytesOut);
            return 1;
        }
    }
    if (reboot && sess)
    {
        // after the restart: the reliable frames each end delivers must be ones the other end sent, in order and
        // without repeats (a lane that mixed old-session bytes in produces frames nobody sent, or loses framing)
        auto check = [&](const std::vector<uint8_t> &in, const std::vector<uint8_t> &out, size_t from, const char *dir) {
            std::vector<Frame> sent, got;
            frames(in, sent, true);
            frames(std::vector<uint8_t>(out.begin() + from, out.end()), got, true);
            size_t j = 0, unknown = 0;
            for (auto &g : got)
            {
                size_t k = j;
                while (k < sent.size() && !(sent[k].msgid == g.msgid && sent[k].payload == g.payload)) k++;
                if (k == sent.size()) unknown++;
                else j = k + 1;
            }
            printf("  %s after reboot: %zu reliable frames, %zu not in order / never sent\n", dir, got.size(), unknown);
            return unknown == 0 ? got.size() : (size_t)-1;
        };
        // the ground capture carries only a handful of reliable frames: require real traffic air->gnd only
        const size_t ag = check(airIn, gndOut, rebootGndOut, "air->gnd"), ga = check(gndIn, airOut, rebootAirOut, "gnd->air");
        bool okr = ag != (size_t)-1 && ga != (size_t)-1 && ag > 100 && gnd.st.relFlush == 0;
        printf("%s sess reboot%s loss %.2f seed %u: gnd sessResets %u, air flush %u gnd flush %u\n", okr ? "OK" : "FAIL",
               sameSess ? " same" : "", loss, seed, gnd.sessResets, air.st.relFlush, gnd.st.relFlush);
        return okr ? 0 : 1;
    }
    if (reboot)
    {
        // after the reboot the reliable lanes restart mid-stream (expected to differ); judge the streams only
        bool okr = air.st.deltaMiss < 20 && air.st.framesOut > 1000;
        printf("%s reboot loss %.2f seed %u: air after reboot: frames out %u, delta misses %u, ground base resets %u\n",
               okr ? "OK" : "FAIL", loss, seed, air.st.framesOut, air.st.deltaMiss, gnd.st.deltaResets);
        return okr ? 0 : 1;
    }
    std::vector<Frame> a1, a2, g1, g2;
    frames(airIn, a1, true); frames(gndOut, a2, true);
    frames(gndIn, g1, true); frames(airOut, g2, true);
    if (getenv("DUMP"))
    {
        for (size_t i = 0; i < g2.size() && i < 5; i++) printf("air egress reliable #%zu msgid %u len %zu\n", i, g2[i].msgid, g2[i].payload.size());
        for (size_t i = 0; i < g1.size(); i++) printf("gnd in reliable #%zu msgid %u len %zu\n", i, g1[i].msgid, g1[i].payload.size());
        std::vector<Frame> all;
        frames(airOut, all, false);
        printf("air egress total frames %zu, bytes %zu\n", all.size(), airOut.size());
    }
    bool ok = sameReliable(a1, a2, "air->gnd") & sameReliable(g1, g2, "gnd->air");
    // every delivered frame (streams included) must be bit-exact some frame that was sent: delta coding must never invent data
    {
        std::vector<Frame> in, out;
        frames(airIn, in, false);
        frames(gndOut, out, false);
        std::vector<std::pair<uint32_t, std::vector<uint8_t>>> set;
        for (auto &f : in) set.push_back({f.msgid, f.payload});
        std::sort(set.begin(), set.end());
        size_t bad = 0;
        for (auto &f : out)
            if (!std::binary_search(set.begin(), set.end(), std::make_pair(f.msgid, f.payload))) bad++;
        const MlinkStats &s = air.st;
        printf("  streams air->gnd: delivered %zu of %zu frames, invented %zu | delta %u full %u miss %u | stream bytes %u vs %u full (%.2fx)\n",
               out.size(), in.size(), bad, s.strDelta, s.strFull, gnd.st.deltaMiss, s.strBytes, s.strRawBytes,
               s.strRawBytes ? (double)s.strBytes / s.strRawBytes : 0.0);
        if (bad) ok = false;
        const MlinkStats &g = gnd.st;
        printf("  streams gnd->air: delta %u full %u miss %u (air decoding the ground's streams)\n", g.strDelta, g.strFull,
               air.st.deltaMiss);
    }
    printf("%s loss %.2f seed %u: reliable air->gnd %zu, gnd->air %zu frames; drops air %u gnd %u\n", ok ? "OK" : "FAIL", loss, seed,
           a1.size(), g1.size(), air.st.relDropFull, gnd.st.relDropFull);
    return ok ? 0 : 1;
}
