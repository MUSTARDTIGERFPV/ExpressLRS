// linkemu: real-time emulation of an MLINK radio link between ArduPilot SITL (air serial) and a GCS (ground serial).
//
//   SITL tcp SERIALn  <->  [air MlinkEndpoint] ~~radio frames~~ [ground MlinkEndpoint]  <->  GCS tcp server
//
// Each frame: ground plans the split (uplink length, downlink grant), sends uplink; if the uplink survives the loss
// model the air side answers with a downlink of at most the grant. Loss is Gilbert-Elliott per direction.
// Control (UDP, text): "loss up 0.2" | "loss down 0.2" | "burst up <pGoodToBad> <pBadToGood> <lossBad>" | "reset"
// Stats: one JSON line per second to --stats.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

#include "../../src/lib/MLINK/mlink.h"
#include "../../src/lib/MLINK/mlink_toa.h"
#include "stocklink.h"
#include "mlrslink.h"

static uint64_t nowUs()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Loss
{
    double pGB = 0, pBG = 1, lossGood = 0, lossBad = 1;
    bool bad = false;
    bool lose(std::mt19937 &rng)
    {
        std::uniform_real_distribution<double> u(0, 1);
        if (bad) { if (u(rng) < pBG) bad = false; }
        else if (u(rng) < pGB) bad = true;
        return u(rng) < (bad ? lossBad : lossGood);
    }
};

static int tcpConnect(const char *host, int port)
{
    int s = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    inet_pton(AF_INET, host, &a.sin_addr);
    if (connect(s, (sockaddr *)&a, sizeof(a)) < 0) { close(s); return -1; }
    int one = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    fcntl(s, F_SETFL, O_NONBLOCK);
    return s;
}

static int listenOn(int port, int type)
{
    int s = socket(AF_INET, type, 0);
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(s, (sockaddr *)&a, sizeof(a)) < 0) { perror("bind"); exit(1); }
    if (type == SOCK_STREAM) listen(s, 1);
    fcntl(s, F_SETFL, O_NONBLOCK);
    return s;
}

// MAVLink RADIO_STATUS (109) for ArduPilot flow control, from sys 255 comp 68
static uint16_t radioStatus(uint8_t *f, uint8_t seq, uint8_t rssi, uint8_t remrssi, uint8_t txbuf)
{
    uint8_t p[9] = {0, 0, 0, 0, rssi, remrssi, txbuf, 0, 0}; // rxerrors u16, fixed u16, rssi, remrssi, txbuf, noise, remnoise
    f[0] = 0xFD; f[1] = 9; f[2] = 0; f[3] = 0; f[4] = seq; f[5] = 255; f[6] = 68; f[7] = 109; f[8] = 0; f[9] = 0;
    memcpy(f + 10, p, 9);
    uint8_t ce = 185;
    uint16_t c = MlinkMav::crc(f + 1, 9 + 9);
    c = MlinkMav::crc(&ce, 1, c);
    f[19] = c & 0xFF; f[20] = c >> 8;
    return 21;
}

template <typename LinkT>
static void runLoop(LinkT &L, int sitl, int gcsL, int gcs, int ctl, FILE *stats, Loss &lossUp, Loss &lossDown, std::mt19937 &rng)
{
        uint64_t t0 = nowUs(), next = t0 + L.slotUs(), nextStat = t0 + 1000000, nextRs = t0 + 10000;
        uint64_t upTot = 0, upOk = 0, dnTot = 0, dnOk = 0;
        uint8_t buf[4096], rsSeq = 0;
        for (;;)
        {
            ssize_t n;
            while ((n = recv(sitl, buf, sizeof(buf), 0)) > 0) L.airIngress(buf, n);
            if (n == 0) return;
            if (gcs < 0) { gcs = accept(gcsL, nullptr, nullptr); if (gcs >= 0) { int one = 1; setsockopt(gcs, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)); fcntl(gcs, F_SETFL, O_NONBLOCK); } }
            if (gcs >= 0)
            {
                size_t room = L.gndIngressRoom();
                if (room && (n = recv(gcs, buf, room < sizeof(buf) ? room : sizeof(buf), 0)) > 0) L.gndIngress(buf, n);
                if (n == 0) { close(gcs); gcs = -1; }
            }
            size_t m;
            while ((m = L.airEgress(buf, sizeof(buf))) > 0) send(sitl, buf, m, MSG_NOSIGNAL);
            while ((m = L.gndEgress(buf, sizeof(buf))) > 0) if (gcs >= 0) send(gcs, buf, m, MSG_NOSIGNAL);
            char cb[256];
            while ((n = recvfrom(ctl, cb, sizeof(cb) - 1, 0, nullptr, nullptr)) > 0)
            {
                cb[n] = 0; char dir[16] = {0}; double a = 0, b = 0, c = 0;
                if (sscanf(cb, "loss %15s %lf", dir, &a) == 2) { Loss &X = dir[0] == 'u' ? lossUp : lossDown; X = Loss{}; X.lossGood = a; }
                else if (sscanf(cb, "burst %15s %lf %lf %lf", dir, &a, &b, &c) == 4) { Loss &X = dir[0] == 'u' ? lossUp : lossDown; X = Loss{}; X.pGB = a; X.pBG = b; X.lossBad = c; }
            }
            uint64_t now = nowUs();
            while (now >= next)
            {
                next += L.slotUs();
                L.slot([&](bool isUp) { bool lost = isUp ? lossUp.lose(rng) : lossDown.lose(rng); if (isUp) { upTot++; upOk += !lost; } else { dnTot++; dnOk += !lost; } return lost; });
            }
            if (now >= nextRs)
            {
                // stock RX: RADIO_STATUS every 10 ms, txbuf = FIFO free percent
                nextRs += 10000;
                uint16_t fl = radioStatus(buf, rsSeq++, 200, 200, 100); // AP SITL ignores txbuf for params anyway
                send(sitl, buf, fl, MSG_NOSIGNAL);
            }
            if (now >= nextStat)
            {
                nextStat += 1000000;
                L.printStats(stats, (now - t0) / 1e6, upOk, upTot, dnOk, dnTot);
                fflush(stats);
            }
            pollfd p[3] = {{sitl, POLLIN, 0}, {gcs >= 0 ? gcs : gcsL, POLLIN, 0}, {ctl, POLLIN, 0}};
            poll(p, 3, 1);
        }
}

static void runBaseline(const std::string &model, uint32_t rate, uint8_t B, bool handset, int sitl, int gcsL, int gcs, int ctl, FILE *stats,
                        Loss &lossUp, Loss &lossDown, std::mt19937 &rng)
{
    if (model == "stock")
    {
        StockLink L(rate, B, handset);
        fprintf(stderr, "stock model: %u Hz, %u B/pkt, handset %d\n", rate, B, handset);
        runLoop(L, sitl, gcsL, gcs, ctl, stats, lossUp, lossDown, rng);
    }
    else
    {
        // --rate is the mLRS frame rate in Hz: 19 -> 53 ms, 31 -> 32 ms, 50 -> 20 ms
        uint32_t ms = rate <= 19 ? 53 : rate <= 31 ? 32 : 20;
        MlrsLink L(ms, 1);
        fprintf(stderr, "mLRS model: %u ms frames\n", ms);
        runLoop(L, sitl, gcsL, gcs, ctl, stats, lossUp, lossDown, rng);
    }
}

int main(int argc, char **argv)
{
    std::string sitlHost = "127.0.0.1", statsPath = "/tmp/linkemu.jsonl";
    int sitlPort = 5802, gcsPort = 5810, ctlPort = 5811;
    MlinkLora lora{MlinkChip::SX126x, 6, 500000, 1, false, 12, true, false};
    uint32_t frameUs = 30000, turnUs = 600, guardUs = 500;
    uint8_t upSharePct = 50;
    unsigned seed = 1;
    std::string model = "mlink";
    bool deltaOn = true, segMaxOn = true, retxFirst = true, drainHeld = true;
    uint32_t stockRate = 333; uint8_t stockB = 10; bool stockHandset = true;
    for (int i = 1; i + 1 < argc; i += 2)
    {
        std::string k = argv[i], v = argv[i + 1];
        if (k == "--sitl-port") sitlPort = atoi(v.c_str());
        else if (k == "--gcs-port") gcsPort = atoi(v.c_str());
        else if (k == "--ctl-port") ctlPort = atoi(v.c_str());
        else if (k == "--stats") statsPath = v;
        else if (k == "--sf") lora.sf = atoi(v.c_str());
        else if (k == "--bw") lora.bwHz = atoi(v.c_str());
        else if (k == "--cr") lora.cr = atoi(v.c_str());
        else if (k == "--pre") lora.preamble = atoi(v.c_str());
        else if (k == "--chip") lora.chip = v == "sx127x" ? MlinkChip::SX127x : v == "sx128x" ? MlinkChip::SX128x : MlinkChip::SX126x;
        else if (k == "--frame-us") frameUs = atoi(v.c_str());
        else if (k == "--turn-us") turnUs = atoi(v.c_str());
        else if (k == "--up-share") upSharePct = atoi(v.c_str());
        else if (k == "--seed") seed = atoi(v.c_str());
        else if (k == "--model") model = v;
        else if (k == "--delta") deltaOn = atoi(v.c_str());
        else if (k == "--segmax") segMaxOn = atoi(v.c_str());
        else if (k == "--retx-first") retxFirst = atoi(v.c_str());
        else if (k == "--drain") drainHeld = atoi(v.c_str());
        else if (k == "--rate") stockRate = atoi(v.c_str());
        else if (k == "--ota") stockB = atoi(v.c_str()) == 8 ? 10 : 5;
        else if (k == "--handset") stockHandset = atoi(v.c_str());
        else { fprintf(stderr, "unknown %s\n", k.c_str()); return 1; }
    }
    std::mt19937 rng(seed);
    Loss lossUp, lossDown;

    static MlinkEndpoint ground(true), air(false);
    ground.setDelta(deltaOn);
    air.setDelta(deltaOn);
    const uint32_t budget = frameUs - 2 * turnUs - guardUs;
    const uint16_t upMin = ground.headerLen() + 2;
    fprintf(stderr, "frame %u us, budget %u us, upMin %u B (%u us), all-down grant %u B\n", frameUs, budget, upMin,
            mlinkToaUs(lora, upMin), mlinkMaxPayload(lora, budget - mlinkToaUs(lora, upMin)));
    {
        // Guaranteed bodies while both ends are busy: the uplink at its shared cap, and the downlink grant that leaves.
        // Segments must fit these or a retransmission can be starved forever when the split moves.
        uint32_t capShared = std::min<uint32_t>(std::max<uint32_t>(mlinkMaxPayload(lora, budget * upSharePct / 100), upMin), MLINK_MAX_PKT);
        uint32_t grantMin = std::min<uint32_t>(mlinkMaxPayload(lora, budget - mlinkToaUs(lora, capShared)), 255);
        ground.pol.segMax = capShared > ground.headerLen() + 2u ? capShared - ground.headerLen() - 2 : 4;
        air.pol.segMax = grantMin > air.headerLen() + 2u ? grantMin - air.headerLen() - 2 : 4;
        if (!segMaxOn) ground.pol.segMax = air.pol.segMax = 0;
        ground.pol.retxFirst = air.pol.retxFirst = retxFirst;
        ground.pol.drainHeld = air.pol.drainHeld = drainHeld;
        fprintf(stderr, "segMax ground %u air %u retxFirst %d drain %d\n", ground.pol.segMax, air.pol.segMax, retxFirst, drainHeld);
    }

    int sitl = -1;
    for (int tries = 0; sitl < 0 && tries < 50; tries++) { sitl = tcpConnect(sitlHost.c_str(), sitlPort); if (sitl < 0) usleep(200000); }
    if (sitl < 0) { fprintf(stderr, "cannot reach SITL %d\n", sitlPort); return 1; }
    int gcsL = listenOn(gcsPort, SOCK_STREAM), gcs = -1, ctl = listenOn(ctlPort, SOCK_DGRAM);
    FILE *stats = fopen(statsPath.c_str(), "w");
    if (model == "stock" || model == "mlrs")
    {
        runBaseline(model, stockRate, stockB, stockHandset, sitl, gcsL, gcs, ctl, stats, lossUp, lossDown, rng);
        return 0;
    }

    uint64_t t0 = nowUs(), nextFrame = t0 + frameUs, nextStat = t0 + 1000000, nextRs = t0 + 200000;
    uint32_t frame = 0, upOk = 0, upTot = 0, downOk = 0, downTot = 0;
    uint64_t airUs = 0, upBytes = 0, downBytes = 0;
    uint8_t rsSeq = 0;
    uint8_t buf[4096], pkt[MLINK_MAX_PKT + 8];

    for (;;)
    {
        uint64_t now = nowUs();
        uint32_t nowMs = (uint32_t)((now - t0) / 1000);
        // ---- serial pumps
        ssize_t n;
        while ((n = recv(sitl, buf, sizeof(buf), 0)) > 0) air.ingress(buf, n, nowMs);
        if (n == 0) { fprintf(stderr, "SITL closed\n"); return 0; }
        if (gcs < 0) { gcs = accept(gcsL, nullptr, nullptr); if (gcs >= 0) { int one = 1; setsockopt(gcs, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one)); fcntl(gcs, F_SETFL, O_NONBLOCK); } }
        if (gcs >= 0)
        {
            while ((n = recv(gcs, buf, sizeof(buf), 0)) > 0) ground.ingress(buf, n, nowMs);
            if (n == 0) { close(gcs); gcs = -1; }
        }
        uint16_t m;
        while ((m = air.egressRead(buf, sizeof(buf))) > 0) send(sitl, buf, m, MSG_NOSIGNAL);
        while ((m = ground.egressRead(buf, sizeof(buf))) > 0) if (gcs >= 0) send(gcs, buf, m, MSG_NOSIGNAL);
        // ---- control
        char cb[256];
        while ((n = recvfrom(ctl, cb, sizeof(cb) - 1, 0, nullptr, nullptr)) > 0)
        {
            cb[n] = 0;
            char dir[16] = {0}; double a = 0, b = 0, c = 0;
            if (sscanf(cb, "loss %15s %lf", dir, &a) == 2) { Loss &L = dir[0] == 'u' ? lossUp : lossDown; L = Loss{}; L.lossGood = a; }
            else if (sscanf(cb, "burst %15s %lf %lf %lf", dir, &a, &b, &c) == 4) { Loss &L = dir[0] == 'u' ? lossUp : lossDown; L = Loss{}; L.pGB = a; L.pBG = b; L.lossBad = c; }
            else if (!strncmp(cb, "reset", 5)) { lossUp = Loss{}; lossDown = Loss{}; }
            fprintf(stderr, "ctl: %s", cb);
        }
        // ---- radio frame
        if (now >= nextFrame)
        {
            nextFrame += frameUs;
            frame++;
            // plan the split
            uint32_t own = ground.backlogBytes(), peer = ground.peerBacklog;
            uint16_t upLen = upMin;
            if (own)
            {
                uint32_t want = upMin + own + 3 * (own / 200 + 1);
                uint32_t cap = peer ? mlinkMaxPayload(lora, budget * upSharePct / 100) : mlinkMaxPayload(lora, budget - mlinkToaUs(lora, 7));
                if (cap < upMin) cap = upMin;
                upLen = (uint16_t)std::min<uint32_t>(want, std::min<uint32_t>(cap, MLINK_MAX_PKT));
            }
            uint32_t upToa = mlinkToaUs(lora, upLen);
            uint16_t grant = mlinkMaxPayload(lora, budget > upToa ? budget - upToa : 0);
            uint16_t ul = ground.buildPacket(pkt, upLen, nowMs, (uint8_t)std::min<uint16_t>(grant, 255));
            airUs += mlinkToaUs(lora, ul);
            upBytes += ul;
            upTot++;
            if (!lossUp.lose(rng))
            {
                upOk++;
                air.onPacket(pkt, ul, nowMs);
                uint16_t dl = air.buildPacket(pkt, air.lastGrant, nowMs);
                airUs += mlinkToaUs(lora, dl);
                downBytes += dl;
                downTot++;
                if (!lossDown.lose(rng)) { downOk++; ground.onPacket(pkt, dl, nowMs); }
            }
        }
        // ---- flow control toward the autopilot
        if (now >= nextRs)
        {
            nextRs += 200000;
            uint32_t bl = air.relBacklog();
            uint8_t txbuf = bl < 8192 ? 100 : bl < 20000 ? 75 : bl < 30000 ? 40 : 10;
            uint16_t fl = radioStatus(buf, rsSeq++, 200, 200, txbuf);
            send(sitl, buf, fl, MSG_NOSIGNAL);
        }
        // ---- stats
        if (now >= nextStat)
        {
            nextStat += 1000000;
            auto js = [](FILE *f, const char *name, const MlinkStats &s) {
                fprintf(f, "\"%s\":{\"pktTx\":%u,\"pktRx\":%u,\"relIn\":%u,\"relOut\":%u,\"segSent\":%u,\"segRetx\":%u,\"segDup\":%u,"
                           "\"strIn\":%u,\"strSent\":%u,\"strSuperseded\":%u,\"strEvicted\":%u,\"framesIn\":%u,\"framesOut\":%u,"
                           "\"framesBad\":%u,\"raw\":%u,\"relDropFull\":%u,\"strAgeSumMs\":%llu}",
                        name, s.pktTx, s.pktRx, s.relBytesIn, s.relBytesOut, s.segSent, s.segRetx, s.segDupRx, s.strIn, s.strSent,
                        s.strSuperseded, s.strEvicted, s.framesIn, s.framesOut, s.framesBad, s.rawFrames, s.relDropFull,
                        (unsigned long long)s.strAgeSumMs);
            };
            fprintf(stats, "{\"t\":%.1f,\"frame\":%u,\"upOk\":%u,\"upTot\":%u,\"downOk\":%u,\"downTot\":%u,\"airUs\":%llu,\"upB\":%llu,\"downB\":%llu,"
                           "\"airRelBacklog\":%u,\"gndRelBacklog\":%u,\"airStrPend\":%u,",
                    (now - t0) / 1e6, frame, upOk, upTot, downOk, downTot, (unsigned long long)airUs, (unsigned long long)upBytes,
                    (unsigned long long)downBytes, air.relBacklog(), ground.relBacklog(), air.backlogBytes() - air.relBacklog());
            js(stats, "air", air.st);
            fputc(',', stats);
            js(stats, "gnd", ground.st);
            fputs("}\n", stats);
            fflush(stats);
        }
        // ---- sleep until something happens or the next frame
        pollfd p[3] = {{sitl, POLLIN, 0}, {gcs >= 0 ? gcs : gcsL, POLLIN, 0}, {ctl, POLLIN, 0}};
        int64_t waitUs = (int64_t)nextFrame - (int64_t)nowUs();
        poll(p, 3, waitUs > 1000 ? (int)(waitUs / 1000) : 0);
    }
}
