#pragma once
// Model of mLRS (olliw42/mLRS f4f7fa1) serial transport, for comparison in linkemu.
//  - fixed frame period (19 Hz = 53 ms, 31 Hz = 32 ms, 50 Hz = 20 ms); each frame = Tx frame then Rx frame
//  - serial payload: 64 B up (Tx frame also carries RC), 82 B down; byte pipe, no MAVLink awareness
//    (mavlinkX header/payload compression ignored here; author's own estimate is ~15%)
//  - ARQ (arq.h): 3-bit seq, 1-bit ack, stop-and-wait. A missed or nacked payload is resent until the retry count
//    (auto: 1, or 2 once >= 800 frames/... in practice 1-2) is exhausted, then the NEXT payload is sent: data is lost.
//  - serial in buffers: 2048 B, overflow drops bytes
#include <cstdint>
#include <cstdio>
#include <deque>
#include <vector>

struct MlrsDir
{
    size_t cap;                 // payload bytes per frame
    std::deque<uint8_t> in;     // serial bytes waiting
    std::vector<uint8_t> cur;   // payload on the air
    uint8_t seq = 0, retries = 0;
    bool fresh = true;          // sender needs a fresh payload
    bool lastDelivered = false; // receiver got cur this frame
    uint8_t rxLastSeq = 0xFF;   // receiver de-dup
    std::deque<uint8_t> out;
    uint64_t sent = 0, resent = 0, dropped = 0, overflow = 0;
};

class MlrsLink
{
public:
    MlrsLink(uint32_t frameMs, uint8_t retryCnt) : frameUs(frameMs * 1000), retryCnt(retryCnt)
    {
        up.cap = 64;
        down.cap = 82;
    }
    uint32_t slotUs() const { return frameUs; }
    void airIngress(const uint8_t *d, size_t n) { push(down, d, n); }
    size_t gndIngressRoom() const { return 2048 - up.in.size(); }
    void gndIngress(const uint8_t *d, size_t n) { push(up, d, n); }
    size_t airEgress(uint8_t *d, size_t max) { return drain(up.out, d, max); }
    size_t gndEgress(uint8_t *d, size_t max) { return drain(down.out, d, max); }

    template <typename L> void slot(L lose)
    {
        bool upOk = !lose(true);
        if (downSentLast) resolve(down, upOk); // this Tx frame carries the ack for last frame's Rx payload
        downSentLast = false;
        txOne(up, upOk);
        if (upOk) // the Rx answers only a Tx frame it heard
        {
            bool downOk = !lose(false);
            resolve(up, downOk); // Rx frame carries the ack for this Tx payload
            txOne(down, downOk);
            downSentLast = true;
        }
        else
            resolve(up, false);
    }
    void printStats(FILE *f, double t, uint64_t upOk, uint64_t upTot, uint64_t dnOk, uint64_t dnTot)
    {
        fprintf(f, "{\"t\":%.1f,\"upOk\":%llu,\"upTot\":%llu,\"downOk\":%llu,\"downTot\":%llu,\"dropped\":%llu,\"dnSent\":%llu,\"dnResent\":%llu,\"upSent\":%llu,\"upResent\":%llu}\n",
                t, (unsigned long long)upOk, (unsigned long long)upTot, (unsigned long long)dnOk, (unsigned long long)dnTot,
                (unsigned long long)(down.overflow + down.dropped + up.dropped), (unsigned long long)down.sent, (unsigned long long)down.resent,
                (unsigned long long)up.sent, (unsigned long long)up.resent);
        fflush(f);
    }
    MlrsDir up, down;

private:
    static void push(MlrsDir &s, const uint8_t *d, size_t n)
    {
        for (size_t i = 0; i < n; i++)
            if (s.in.size() < 2048) s.in.push_back(d[i]);
            else s.overflow++;
    }
    static size_t drain(std::deque<uint8_t> &q, uint8_t *d, size_t max)
    {
        size_t n = 0;
        while (n < max && !q.empty()) { d[n++] = q.front(); q.pop_front(); }
        return n;
    }
    void txOne(MlrsDir &s, bool ok)
    {
        if (s.fresh)
        {
            s.cur.clear();
            while (s.cur.size() < s.cap && !s.in.empty()) { s.cur.push_back(s.in.front()); s.in.pop_front(); }
            s.seq = (s.seq + 1) & 7;
            s.retries = 0;
            s.fresh = false;
        }
        if (s.cur.empty()) { s.fresh = true; return; }
        s.sent++;
        if (ok && s.rxLastSeq != s.seq)
        {
            s.rxLastSeq = s.seq;
            s.out.insert(s.out.end(), s.cur.begin(), s.cur.end());
        }
        s.lastDelivered = ok;
    }
    void resolve(MlrsDir &s, bool ackHeard)
    {
        if (s.cur.empty()) { s.fresh = true; return; }
        bool acked = ackHeard && s.lastDelivered;
        if (acked) { s.fresh = true; return; }
        if (++s.retries > retryCnt)
        {
            if (!s.lastDelivered && s.rxLastSeq != s.seq) s.dropped += s.cur.size(); // never arrived: lost for good
            s.fresh = true;
            return;
        }
        s.resent++;
    }
    uint32_t frameUs;
    uint8_t retryCnt;
    bool downSentLast = false;
};
