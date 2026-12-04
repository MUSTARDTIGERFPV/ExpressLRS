// Native unit test for single-wire CRSF bay MAVLink tunneling (BAY-MAVLINK.md).
// Tests: 0xAA codec, window budget arithmetic, credit loop, seq-gap resync with MlinkEndpoint, and liveness/reboot.
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>
#include "../../src/lib/MLINK/mlink_bay.h"
#include "../../src/lib/MLINK/mlink.h"

static MlinkEndpoint *makeEndpoint(bool ground)
{
    void *mem = calloc(1, sizeof(MlinkEndpoint));
    assert(mem != nullptr);
    return new (mem) MlinkEndpoint(ground);
}

static constexpr uint8_t ADDR_TX_MOD = 0xEE;
static constexpr uint8_t ADDR_RADIO = 0xEA;

static std::vector<uint8_t> makeMavlinkV2Heartbeat(uint8_t seq, uint8_t sys = 255, uint8_t comp = 190)
{
    // MAVLink v2 HEARTBEAT (msgid = 0, payload = 9 B, CRC_EXTRA = 50)
    std::vector<uint8_t> f(10 + 9 + 2, 0);
    f[0] = 0xFD;
    f[1] = 9;
    f[2] = 0; // incompat
    f[3] = 0; // compat
    f[4] = seq;
    f[5] = sys;
    f[6] = comp;
    f[7] = 0; f[8] = 0; f[9] = 0; // msgid 0
    f[10 + 4] = 6; // MAV_TYPE_GCS
    f[10 + 5] = 8; // MAV_AUTOPILOT_INVALID
    f[10 + 8] = 3; // mavlink_version
    uint16_t c = MlinkMav::crc(f.data() + 1, 9 + 9);
    uint8_t extra = 50;
    c = MlinkMav::crc(&extra, 1, c);
    f[19] = (uint8_t)(c & 0xFF);
    f[20] = (uint8_t)(c >> 8);
    return f;
}

static void testCodec()
{
    uint8_t frame[64];
    uint8_t body[56];
    for (int i = 0; i < 56; i++)
        body[i] = (uint8_t)(i * 3 + 7);

    // DATA 1..56 B roundtrip
    for (uint8_t len = 1; len <= BAY_MAV_MAX_BODY; len++)
    {
        uint8_t wl = bayMavBuildFrame(frame, ADDR_TX_MOD, ADDR_RADIO, BAY_MAV_KIND_DATA, len, body, len);
        assert(wl == BAY_MAV_HDR_OVERHEAD + len);
        assert(wl <= 64);
        assert(frame[0] == 0xC8);
        assert(frame[1] == 6 + len);
        assert(frame[2] == 0xAA);

        BayMavParsed p;
        assert(bayMavParseFrame(frame, wl, ADDR_TX_MOD, ADDR_RADIO, p, true));
        assert(p.kind == BAY_MAV_KIND_DATA);
        assert(p.seq == len);
        assert(p.bodyLen == len);
        assert(memcmp(p.body, body, len) == 0);

        // Wrong direction rejected
        assert(!bayMavParseFrame(frame, wl, ADDR_RADIO, ADDR_TX_MOD, p, true));

        // Corrupt CRC rejected
        frame[wl - 1] ^= 1;
        assert(!bayMavParseFrame(frame, wl, ADDR_TX_MOD, ADDR_RADIO, p, true));
    }

    // Body > 56 rejected
    assert(bayMavBuildFrame(frame, ADDR_TX_MOD, ADDR_RADIO, BAY_MAV_KIND_DATA, 0, body, 57) == 0);

    // HEARTBEAT roundtrip
    uint8_t hbLen = bayMavBuildHeartbeat(frame, ADDR_RADIO, ADDR_TX_MOD, 42, 4096, BAY_MAV_FLAG_DATA_WAITING);
    assert(hbLen == BAY_MAV_HB_WIRE_LEN);
    assert(hbLen == 11);
    BayMavParsed hp;
    assert(bayMavParseFrame(frame, hbLen, ADDR_RADIO, ADDR_TX_MOD, hp, true));
    assert(hp.kind == BAY_MAV_KIND_HEARTBEAT);
    assert(hp.seq == 42);
    assert(hp.credit == 4096);
    assert(hp.flags == BAY_MAV_FLAG_DATA_WAITING);
    printf("testCodec: OK\n");
}

static void testWindowBudget()
{
    // 1.87 Mbaud across all MLINK rungs (must not overflow uint32 at 150 ms!)
    assert(bayMavWindowBudget(1870000, 20000, 26) == 400);
    assert(bayMavWindowBudget(1870000, 60000, 26) == 400);
    assert(bayMavWindowBudget(1870000, 100000, 26) == 400);
    assert(bayMavWindowBudget(1870000, 150000, 26) == 400);

    // 400 kbaud at 500 Hz (2 ms): win = 400000*2000*87/1e9 = 69 B; 69 - (26 + 12) = 31 B
    assert(bayMavWindowBudget(400000, 2000, 26) == 31);

    // 115.2 kbaud at 250 Hz (4 ms): win = 40 B; 40 - (26 + 12) = 2 B
    assert(bayMavWindowBudget(115200, 4000, 26) == 2);

    // Used exceeds window -> 0 (no underflow)
    assert(bayMavWindowBudget(115200, 2000, 26) == 0);
    printf("testWindowBudget: OK\n");
}

static void testSeqGapAndResync()
{
    MlinkEndpoint *ep = makeEndpoint(true);
    BayMavSeqRx rxSeq;
    uint8_t frame[64];

    // Send 4 MAVLink heartbeats split across 0xAA DATA chunks, dropping chunk #1 in the middle
    std::vector<uint8_t> stream;
    for (int i = 0; i < 4; i++)
    {
        auto hb = makeMavlinkV2Heartbeat((uint8_t)i);
        stream.insert(stream.end(), hb.begin(), hb.end());
    }
    // 4 * 21 = 84 bytes -> chunk into 12-byte 0xAA frames (7 frames, seq 10..16)
    uint8_t txSeq = 10;
    for (size_t off = 0; off < stream.size(); off += 12)
    {
        uint8_t n = (uint8_t)(stream.size() - off < 12 ? stream.size() - off : 12);
        uint8_t wl = bayMavBuildFrame(frame, ADDR_TX_MOD, ADDR_RADIO, BAY_MAV_KIND_DATA, txSeq++, stream.data() + off, n);
        // Drop chunk with seq 11 (cuts heartbeat #0 in half and starts #1)
        if (txSeq - 1 == 11)
            continue;
        BayMavParsed p;
        assert(bayMavParseFrame(frame, wl, ADDR_TX_MOD, ADDR_RADIO, p, true));
        if (rxSeq.onData(p.seq))
            ep->ingressReset();
        ep->ingress(p.body, p.bodyLen, 100);
    }
    assert(rxSeq.gaps == 1);
    // Heartbeats #2 and #3 (after resync) must be cleanly parsed
    assert(ep->st.framesIn >= 2);
    assert(ep->st.framesBad == 0);
    printf("testSeqGapAndResync: OK (framesIn=%u, gaps=%u)\n", ep->st.framesIn, rxSeq.gaps);
    ep->~MlinkEndpoint();
    free(ep);
}

static void testCreditAndLiveness()
{
    BayMavCreditTx txCred;
    // Before first heartbeat: credit is 0 -> nothing allowed
    assert(txCred.allowed(56) == 0);

    // Module advertises 100 B credit
    txCred.onHeartbeat(100);
    uint16_t s1 = txCred.allowed(56);
    assert(s1 == 56);
    txCred.onSent(s1);
    uint16_t s2 = txCred.allowed(56);
    assert(s2 == 44);
    txCred.onSent(s2);
    assert(txCred.allowed(56) == 0); // stalled until next heartbeat

    // Next heartbeat restores credit
    txCred.onHeartbeat(4096);
    assert(txCred.allowed(56) == 56);

    // Simulated liveness timeout + peer reboot with arbitrary seq (no false gap after timeout reset)
    BayMavSeqRx rxSeq;
    assert(!rxSeq.onData(200));
    assert(!rxSeq.onData(201));
    assert(rxSeq.gaps == 0);

    // Simulate 1000 ms timeout -> reset seq sync (peer rebooted at seq 5)
    rxSeq.reset();
    assert(!rxSeq.onData(5));
    assert(!rxSeq.onData(6));
    assert(rxSeq.gaps == 0);

    // Now inject an actual gap
    assert(rxSeq.onData(8));
    assert(rxSeq.gaps == 1);

    // Verify MlinkEndpoint::ingressFree() reports full ring initially
    MlinkEndpoint *ep = makeEndpoint(true);
    uint16_t f0 = ep->ingressFree();
    assert(f0 >= 4096);
    printf("testCreditAndLiveness: OK (ingressFree=%u)\n", f0);
    ep->~MlinkEndpoint();
    free(ep);
}

int main()
{
    testCodec();
    testWindowBudget();
    testSeqGapAndResync();
    testCreditAndLiveness();
    printf("ALL BAY-MAVLINK NATIVE TESTS PASSED\n");
    return 0;
}
