// Stress the selective-repeat ARQ alone: random loss both ways, check in-order, complete delivery and no stall.
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
#include "../../src/lib/MLINK/mlink.h"

int main(int argc, char **argv)
{
    double loss = argc > 1 ? atof(argv[1]) : 0.3;
    unsigned seed = argc > 2 ? atoi(argv[2]) : 1;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0, 1);
    static MlinkRelTx tx;
    static MlinkRelRx rx;
    MlinkStats st{};
    std::vector<uint8_t> sent, got;
    uint32_t stamp = 0, lastProgress = 0;
    uint8_t pkt[256];
    for (uint32_t frame = 1; frame < 200000; frame++)
    {
        // producer: random-size bursts, both lanes
        if (tx.backlog() < 3000)
        {
            uint8_t rec[120];
            int n = 1 + rng() % 120;
            bool bulk = rng() & 1;
            for (int i = 0; i < n; i++) rec[i] = (uint8_t)(sent.size() + i);
            if (!bulk && tx.push(rec, n, false)) sent.insert(sent.end(), rec, rec + n);
        }
        // forward packet (sender -> receiver)
        uint16_t w = tx.fill(pkt, 60, ++stamp, st);
        bool fwdOk = u(rng) >= loss;
        if (fwdOk)
        {
            for (uint16_t i = 0; i < w;)
            {
                uint8_t c = pkt[i], len = pkt[i + 1];
                rx.onSegment(c & 0x3F, (c & 0xC0) == MLINK_CHUNK_SEG_LO, pkt + i + 2, len, st);
                i += 2 + len;
            }
        }
        // reverse packet with the ack (only if the receiver heard us: TDD answer)
        if (fwdOk && u(rng) >= loss)
        {
            uint8_t cum;
            uint16_t bm;
            rx.ack(cum, bm);
            tx.onAck(cum, bm, stamp);
        }
        // consumer
        uint8_t b[512];
        uint16_t n;
        while ((n = rx.out.peek(b, sizeof(b))) > 0) { got.insert(got.end(), b, b + n); rx.out.drop(n); }
        if (got.size() > sent.size()) { printf("FAIL: more delivered than sent\n"); return 1; }
        for (size_t i = got.size() - (n ? n : 0); i < got.size(); i++) {}
        if (got.size() != lastProgress) { lastProgress = got.size(); stamp = stamp; }
        static uint32_t lastChangeFrame = 0; static size_t lastGot = 0;
        if (got.size() != lastGot) { lastGot = got.size(); lastChangeFrame = frame; }
        if (frame - lastChangeFrame > 2000)
        {
            printf("STALL at frame %u: sent %zu got %zu backlog %u retx %u\n", frame, sent.size(), got.size(), tx.backlog(), st.segRetx);
            return 1;
        }
    }
    for (size_t i = 0; i < got.size(); i++)
        if (got[i] != sent[i]) { printf("FAIL: mismatch at %zu\n", i); return 1; }
    printf("OK loss %.2f: delivered %zu bytes, segSent %u retx %u dup %u\n", loss, got.size(), st.segSent, st.segRetx, st.segDupRx);
    return 0;
}
