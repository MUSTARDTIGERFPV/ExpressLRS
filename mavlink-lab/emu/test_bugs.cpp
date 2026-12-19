// Deterministic regression tests for MLINK core protocol fixes (H4, M4, M6, M7, M11, L7).
#include <cstdio>
#include <cstring>
#include <new>
#include "../../src/lib/MLINK/mlink.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } else { printf("PASS: %s\n", msg); } } while (0)

static void makeStatustext(uint8_t *f, uint16_t &len, const char *txt)
{
    uint8_t pl[51] = {0};
    pl[0] = 6;
    size_t n = strlen(txt);
    if (n > 50) n = 50;
    memcpy(pl + 1, txt, n);
    uint8_t plen = (uint8_t)(1 + n);
    f[0] = 0xFD; f[1] = plen; f[2] = 0; f[3] = 0; f[4] = 0; f[5] = 255; f[6] = 190;
    f[7] = 253; f[8] = 0; f[9] = 0;
    memcpy(f + 10, pl, plen);
    uint16_t c = MlinkMav::crc(f + 1, 9 + plen);
    uint8_t ce = 83;
    c = MlinkMav::crc(&ce, 1, c);
    f[10 + plen] = c & 0xFF; f[11 + plen] = c >> 8;
    len = (uint16_t)(12 + plen);
}

static void makeCmdLong(uint8_t *f, uint16_t &len, uint16_t cmd, float p1, bool badCrc)
{
    uint8_t pl[33] = {0};
    memcpy(pl, &p1, 4);
    pl[28] = cmd & 0xFF; pl[29] = cmd >> 8;
    pl[30] = 1; pl[31] = 68; pl[32] = 0;
    f[0] = 0xFD; f[1] = 33; f[2] = 0; f[3] = 0; f[4] = 0; f[5] = 255; f[6] = 190;
    f[7] = 76; f[8] = 0; f[9] = 0;
    memcpy(f + 10, pl, 33);
    uint16_t c = MlinkMav::crc(f + 1, 9 + 33);
    uint8_t ce = 152;
    c = MlinkMav::crc(&ce, 1, c);
    if (badCrc) c ^= 0x1234;
    f[43] = c & 0xFF; f[44] = c >> 8;
    len = 45;
}

static void resetEp(MlinkEndpoint &ep, bool isGround, uint8_t sess)
{
    ep.~MlinkEndpoint();
    for (volatile uint8_t *z = (volatile uint8_t *)(void *)&ep, *e = z + sizeof(ep); z < e; z++) *z = 0;
    new (&ep) MlinkEndpoint(isGround);
    ep.setSession(sess);
}

int main()
{
    static MlinkEndpoint gnd(true), air(false);
    uint8_t pa[300], pb[300], f[300], buf[512];
    uint16_t fl;

    // H4a: Speed slot B must not splice new-session bytes after reboot when slot A is lost
    resetEp(gnd, true, 0x11);
    resetEp(air, false, 0x22);
    for (int i = 0; i < 4; i++)
    {
        uint16_t la = gnd.buildPacket(pa, 100, i * 20, 100, 0);
        air.onPacket(pa, la, i * 20, 0);
        uint16_t ld = air.buildPacket(pa, 100, i * 20, 0, 0);
        gnd.onPacket(pa, ld, i * 20, 0);
    }
    // Reboot ground with new session 0x33, enqueue data, drop A, deliver B only
    resetEp(gnd, true, 0x33);
    makeStatustext(f, fl, "NEW_SESSION_PAYLOAD_MUST_NOT_LEAK");
    gnd.ingress(f, fl, 100);
    gnd.ingress(f, fl, 100);
    uint16_t la = gnd.buildPacket(pa, 100, 100, 100, 0); (void)la;
    uint16_t lb = gnd.buildPacket(pb, 100, 100, 100, 1);
    uint32_t outBefore = air.st.relBytesOut;
    air.onPacket(pb, lb, 100, 1);
    CHECK(air.sessResets == 1 && air.sessPeer() == 0x33 && air.st.relBytesOut == outBefore,
          "H4a speed slot B carries SESS and resets peer without splicing");

    // H4b: Speed slot B with body too small for SESS? No segments emitted either; and false-ACK blocked
    resetEp(gnd, true, 0x11);
    resetEp(air, false, 0x22);
    for (int i = 0; i < 4; i++)
    {
        uint16_t l1 = gnd.buildPacket(pa, 100, i * 20, 100, 0);
        air.onPacket(pa, l1, i * 20, 0);
        uint16_t l2 = air.buildPacket(pa, 100, i * 20, 0, 0);
        gnd.onPacket(pa, l2, i * 20, 0);
    }
    makeStatustext(f, fl, "OLD_UNACKED_AIR_DATA");
    air.pol.segMax = 10;
    for (int i = 0; i < 6; i++) air.ingress(f, fl, 200);
    for (int i = 0; i < 10; i++)
    {
        uint16_t l1 = air.buildPacket(pa, 100, 200 + i * 20, 0, 0);
        gnd.onPacket(pa, l1, 200 + i * 20, 0);
        while (gnd.egressRead(buf, sizeof(buf))) {}
        uint16_t l2 = gnd.buildPacket(pa, 100, 200 + i * 20, 100, 0);
        air.onPacket(pa, l2, 200 + i * 20, 0);
    }
    // Queue 1 more unacked packet on air
    air.ingress(f, fl, 500);
    air.buildPacket(pa, 100, 500, 0, 0);
    resetEp(gnd, true, 0x44);
    gnd.buildPacket(pa, 100, 520, 100, 0);
    lb = gnd.buildPacket(pb, 100, 520, 100, 1);
    air.onPacket(pb, lb, 520, 1);
    CHECK(air.sessResets == 1 && gnd.sessPending(), "H4b speed slot B triggers clean session reset");

    // M11: Same-session (1/255) reboot during SESS_ECHO window must still reset peer
    resetEp(gnd, true, 0x11);
    resetEp(air, false, 0x22);
    la = gnd.buildPacket(pa, 100, 0, 100, 0);
    air.onPacket(pa, la, 0, 0);
    la = air.buildPacket(pa, 100, 0, 0, 0);
    gnd.onPacket(pa, la, 0, 0);
    // gnd now has sessAcked=true, sessReply=3 -> emits SESS_ECHO(0x11, 0x22)
    la = gnd.buildPacket(pa, 100, 20, 100, 0);
    // air reboots with SAME session 0x22 before receiving that SESS_ECHO
    resetEp(air, false, 0x22);
    air.onPacket(pa, la, 20, 0);
    CHECK(!air.sessIsAcked() && air.sessPeer() == 0, "M11 rebooted air ignores stale SESS_ECHO before sending SESS");
    // Next frame: air sends SESS(0x22, 0), gnd resets!
    uint16_t ld = air.buildPacket(pa, 100, 20, 0, 0);
    gnd.onPacket(pa, ld, 20, 0);
    CHECK(gnd.sessResets == 1, "M11 peer detects same-session reboot and resets");
    // Handshake completes cleanly after reset
    for (int i = 0; i < 4; i++)
    {
        la = gnd.buildPacket(pa, 100, 40 + i * 20, 100, 0);
        air.onPacket(pa, la, 40 + i * 20, 0);
        ld = air.buildPacket(pa, 100, 40 + i * 20, 0, 0);
        gnd.onPacket(pa, ld, 40 + i * 20, 0);
    }
    CHECK(air.sessIsAcked() && gnd.sessIsAcked() && air.sessPeer() == 0x11 && gnd.sessPeer() == 0x22,
          "M11 handshake converges after same-session reboot");

    // M4: Stalled egress must not trigger retransmit storm, and must drain once reader returns
    resetEp(gnd, true, 0);
    resetEp(air, false, 0);
    gnd.pol.segMax = 40;
    air.pol.segMax = 40;
    makeStatustext(f, fl, "STALL_TEST_PAYLOAD_1234567890_ABCDEFGHIJ");
    for (int i = 0; i < 300; i++)
    {
        if (i < 200) gnd.ingress(f, fl, i * 20);
        la = gnd.buildPacket(pa, 120, i * 20, 120, 0);
        air.onPacket(pa, la, i * 20, 0);
        ld = air.buildPacket(pa, 120, i * 20, 0, 0);
        gnd.onPacket(pa, ld, i * 20, 0);
    }
    printf("  M4 info: segSent=%u segRetx=%u segDupRx=%u egressAvail=%u\n",
           gnd.st.segSent, gnd.st.segRetx, air.st.segDupRx, air.egressAvail());
    CHECK(gnd.st.segRetx == 0 && air.st.segDupRx == 0, "M4 zero retransmit storm at 0% loss while egress is stalled");
    uint32_t drained = 0;
    for (int i = 300; i < 600 && (gnd.relBacklog() || air.egressAvail()); i++)
    {
        while (uint16_t n = air.egressRead(buf, sizeof(buf))) drained += n;
        la = gnd.buildPacket(pa, 120, i * 20, 120, 0);
        air.onPacket(pa, la, i * 20, 0);
        ld = air.buildPacket(pa, 120, i * 20, 0, 0);
        gnd.onPacket(pa, ld, i * 20, 0);
    }
    while (uint16_t n = air.egressRead(buf, sizeof(buf))) drained += n;
    CHECK(gnd.relBacklog() == 0 && drained > 0, "M4 resumes and drains cleanly once egressRead is called");

    // M7: uint16_t overflow in mlinkRecordLen and 0xFE/0xFD rejected in MlinkStreamRx::onChunk
    uint8_t bad1[4] = {0xFE, 0xFE, 0xFF, 0x00};
    uint8_t bad2[4] = {0xFE, 0xFD, 0xFF, 0x00};
    uint8_t bad3[4] = {0xFE, 0x19, 0x01, 0x00}; // 281 > 280
    CHECK(mlinkRecordLen(bad1, 4) == 0 && mlinkRecordLen(bad2, 4) == 0 && mlinkRecordLen(bad3, 4) == 0,
          "M7 mlinkRecordLen rejects overflowing and >280 raw 0xFE records");
    MlinkStreamRx srx;
    srx.init(4);
    uint8_t chunk[6] = {MLINK_CHUNK_STREAM | 0, 0x01, 0xFE, 0xFE, 0xFF, 0x00};
    uint8_t recOut[300];
    uint16_t recLen = 99;
    MlinkStats st{};
    CHECK(srx.onChunk(chunk, sizeof(chunk), recOut, recLen, st) == 0 && recLen == 0,
          "M7 MlinkStreamRx::onChunk rejects 0xFE raw record");

    // M6: Short packet ignored without reading stale buffer
    resetEp(air, false, 0);
    air.lastGrant = 0x55;
    memset(pa, 0xAB, sizeof(pa));
    air.onPacket(pa, 5, 10, 0);
    air.onPacket(pa, 16, 10, 0);
    CHECK(air.lastGrant == 0x55 && air.st.pktRx == 0, "M6 short packet (< peerExtHdr + 6) ignored");

    // M7b: 1-byte trailing CTRL/SEG chunk at end of packet does not overread
    resetEp(air, false, 0);
    memset(pa, 0, 32);
    pa[11] = 40; // grant
    pa[15] = MLINK_CHUNK_CTRL; // truncated: end = 16, i = 15
    air.onPacket(pa, 18, 10, 0);
    CHECK(air.ctrlInNew == false && air.lastGrant == 40, "M7b truncated trailing CTRL chunk ignored");

    // L7: Local command requires valid CRC and ground side
    resetEp(gnd, true, 0);
    resetEp(air, false, 0);
    makeCmdLong(f, fl, 31010, 11.0f, true);
    gnd.ingress(f, fl, 10);
    CHECK(gnd.localRateCmd == -2 && gnd.st.framesBad == 1, "L7 local cmd with bad CRC rejected");
    makeCmdLong(f, fl, 31010, 11.0f, false);
    air.ingress(f, fl, 10);
    CHECK(air.localRateCmd == -2, "L7 local cmd ignored on air side");
    gnd.ingress(f, fl, 10);
    CHECK(gnd.localRateCmd == 11, "L7 valid local cmd accepted on ground side");

    // Imp3/4: maxInflightChunkLen tracks largest unacked segment and drops to 0 on ACK; ground bulk cap <= 16 KB
    resetEp(gnd, true, 0);
    resetEp(air, false, 0);
    gnd.pol.segMax = 50;
    air.pol.segMax = 50;
    makeStatustext(f, fl, "OVERSIZE_SEGMENT_ACROSS_STEP_DOWN_TEST");
    gnd.ingress(f, fl, 10);
    gnd.ingress(f, fl, 10);
    la = gnd.buildPacket(pa, 120, 10, 120, 0);
    CHECK(gnd.maxInflightChunkLen() >= 30 && gnd.maxInflightChunkLen() <= 50,
          "Imp3 maxInflightChunkLen reports largest unacked segment chunk");
    // Drop to smaller segMax and verify existing segment still transmits when given full-frame room
    gnd.pol.segMax = 28;
    uint16_t laSmall = gnd.buildPacket(pb, 40, 30, 40, 0); (void)laSmall; // too small for unacked chunk
    air.onPacket(pa, la, 30, 0); // now deliver original
    ld = air.buildPacket(pb, 120, 30, 0, 0);
    gnd.onPacket(pb, ld, 30, 0);
    // Drain any remaining smaller segment
    for (int i = 0; i < 4 && gnd.relBacklog(); i++)
    {
        la = gnd.buildPacket(pa, 120, 50 + i * 20, 120, 0);
        air.onPacket(pa, la, 50 + i * 20, 0);
        ld = air.buildPacket(pb, 120, 50 + i * 20, 0, 0);
        gnd.onPacket(pb, ld, 50 + i * 20, 0);
    }
    CHECK(gnd.maxInflightChunkLen() == 0, "Imp3 maxInflightChunkLen clears to 0 after ACK");

    printf("TOTAL_FAIL=%d\n", fails);
    return fails ? 1 : 0;
}
