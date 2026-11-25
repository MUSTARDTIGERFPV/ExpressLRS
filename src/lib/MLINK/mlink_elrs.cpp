#if defined(MLINK)
#include "mlink_elrs.h"
#include "mlink_toa.h"
// avoid OTA.h here (LDF): the two constants and the CRC seed are all MLINK needs
extern uint16_t OtaCrcInitializer;
#define PACKET_TYPE_LINKSTATS 0b00
#define OTA8_PACKET_SIZE 13U
#include <Arduino.h>
#include <new>
#include <cstdlib>

bool OtaIsMlink = false;
MlinkEndpoint *mlinkEp = nullptr;

static portMUX_TYPE mlinkMux = portMUX_INITIALIZER_UNLOCKED;
#define MLINK_LOCK() portENTER_CRITICAL_SAFE(&mlinkMux)
#define MLINK_UNLOCK() portEXIT_CRITICAL_SAFE(&mlinkMux)

static MlinkLora air{MlinkChip::SX128x, 6, 812500, 1, true, 12, true, false};
static uint8_t maxLen = 66;

// ---------------- frame mode ----------------
// One timer interval = one frame = [uplink][downlink]. The uplink of frame k announces the downlink grant G of frame
// k+1 (the endpoint's grant byte); the grant fixes where the RX's downlink starts:
//   dlStart(G) = frame - GUARD - ToA(G)              (from the uplink's air start)
//   upMax(G)   = longest uplink ending TURN before dlStart(G)
// An RX that missed the announcement uses gDef, the grant that is safe for the longest uplink the TX ever sends, so
// a lost uplink costs at most that frame's slot size, never a collision.
#define MLINK_GUARD_US 700     // downlink ends this long before the next uplink starts (TX startup + RX_DONE ISR)
#define MLINK_TURN_US 1000     // uplink end -> downlink start (RX packet processing, then build + SPI + TX startup)
#define MLINK_TOCK_LEAD_US 300 // RX tock (hop, nonce) this long before the next uplink starts
#define MLINK_DL_LATENCY_US 600 // RX tick -> downlink on air (build, SPI write, TX startup)
static uint32_t frameUs = 24000;
static uint8_t upMaxFor[256];  // by grant
static uint8_t grantFor[256];  // by uplink length: largest grant that still lets this uplink through
static uint8_t gDef = 0, upCap = 0, upShareCap = 0, upMinLen = 0;
static uint8_t txCurGrant = 0; // TX: grant announced for the current frame
static volatile uint8_t rxAnnGrant = 0;
static volatile bool rxAnnValid = false;
static uint8_t rxGrantThis = 0; // RX: grant for the current frame (set at the previous tick)

void MlinkInit(bool isGround)
{
    // the endpoint's windows/tables rely on zeroed state (as static objects get on the host): calloc + placement new
    if (!mlinkEp)
        mlinkEp = new (calloc(1, sizeof(MlinkEndpoint))) MlinkEndpoint(isGround);
}

// time on air per packet length, filled in task context: the ISR may not touch the FPU on ESP32
static uint16_t toaTable[256];

void MlinkSetAirParams(uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t len, uint32_t frame, bool isGround)
{
    air.sf = sf;
    // SX1280 CR codes: 0x01..0x04 = 4/5..4/8, 0x05/0x06/0x07 = LI 4/5, 4/6, 4/8
    air.longInterleave = crLi >= 0x05;
    air.cr = crLi == 0x07 ? 4 : crLi == 0x06 ? 2 : crLi == 0x05 ? 1 : crLi;
    air.preamble = preamble;
    maxLen = len;
    frameUs = frame;
    for (uint16_t l = 0; l < 256; l++)
        toaTable[l] = (uint16_t)mlinkToaUs(air, l);
    // frame tables
    const uint8_t gMin = (uint8_t)(5 + 4 + 2 + 3);  // air header + CRC + a little body
    upMinLen = (uint8_t)(11 + 4 + 2);              // ground header + CRC
    for (uint16_t G = 0; G <= maxLen; G++)
    {
        int32_t dlStart = (int32_t)frameUs - MLINK_GUARD_US - (int32_t)toaTable[G];
        uint8_t best = 0;
        for (uint16_t L = 1; L <= maxLen; L++)
            if ((int32_t)toaTable[L] + MLINK_TURN_US <= dlStart)
                best = (uint8_t)L;
        upMaxFor[G] = best;
    }
    for (uint16_t L = 0; L <= maxLen; L++)
    {
        uint8_t g = 0;
        for (uint16_t G = gMin; G <= maxLen; G++)
            if (upMaxFor[G] >= L)
                g = (uint8_t)G;
        grantFor[L] = g;
    }
    // longest uplink the TX may ever send: it must leave room for at least the minimum downlink
    upCap = upMaxFor[gMin] < maxLen ? upMaxFor[gMin] : maxLen;
    gDef = grantFor[upCap];
    // when both ends are busy the uplink gets at most half of the frame's airtime
    upShareCap = upMinLen;
    for (uint16_t L = upMinLen; L <= upCap; L++)
        if (toaTable[L] <= (frameUs - MLINK_GUARD_US - MLINK_TURN_US) / 2)
            upShareCap = (uint8_t)L;
    txCurGrant = gDef;
    rxAnnValid = false;
    rxGrantThis = gDef;
    if (mlinkEp)
    {
        // segments must fit the smallest body each side can count on while busy
        const uint8_t gBusy = grantFor[upShareCap];
        mlinkEp->pol.segMax = isGround ? (uint16_t)(upShareCap - 11 - 4 - 2) : (uint16_t)(gBusy > 11 ? gBusy - 5 - 4 - 2 : 4);
    }
}

uint8_t MlinkSyncPadLen()
{
    // a SYNC carries no announcement: the RX will use gDef next frame, so must we
    uint8_t l = upMaxFor[txCurGrant];
    txCurGrant = gDef;
    return l < 14 ? 14 : l;
}

int32_t ICACHE_RAM_ATTR MlinkPfdSlackUs(uint8_t rxLen)
{
    // tock = next uplink start - TOCK_LEAD; the uplink started ToA(len) before RX_DONE
    return (int32_t)frameUs - (int32_t)toaTable[rxLen] - MLINK_TOCK_LEAD_US;
}

uint32_t ICACHE_RAM_ATTR MlinkRxNextTickOffsetUs()
{
    // called at the tick of frame k, after the downlink went out: plan frame k+1 (uplink k carried its grant)
    rxGrantThis = rxAnnValid ? rxAnnGrant : gDef;
    rxAnnValid = false;
    if (rxGrantThis > maxLen)
        rxGrantThis = gDef;
    // tick offset from the tock: tock is TOCK_LEAD before the uplink, the downlink goes on air DL_LATENCY after the tick
    int32_t dlStart = (int32_t)frameUs - MLINK_GUARD_US - (int32_t)toaTable[rxGrantThis];
    int32_t off = dlStart + MLINK_TOCK_LEAD_US - MLINK_DL_LATENCY_US;
    return off > 1000 ? (uint32_t)off : 1000;
}

uint32_t ICACHE_RAM_ATTR MlinkToaUs(uint8_t len) { return toaTable[len]; }
uint8_t MlinkMaxLen() { return maxLen; }

void ICACHE_RAM_ATTR MlinkCrcSet(uint8_t *pkt, uint8_t len)
{
    uint16_t c = MlinkMav::crc(pkt, len - 2, OtaCrcInitializer ^ 0x4D4C);
    pkt[len - 2] = c & 0xFF;
    pkt[len - 1] = c >> 8;
}

bool ICACHE_RAM_ATTR MlinkCrcOk(const uint8_t *pkt, uint8_t len)
{
    if (len < 4)
        return false;
    uint16_t c = MlinkMav::crc(pkt, len - 2, OtaCrcInitializer ^ 0x4D4C);
    return pkt[len - 2] == (c & 0xFF) && pkt[len - 1] == (c >> 8);
}

void MlinkSerialIn(const uint8_t *d, uint32_t n)
{
    if (!mlinkEp)
        return;
    const uint32_t now = millis();
    // small pieces so a radio ISR never waits long for the lock
    for (uint32_t i = 0; i < n; i += 32)
    {
        uint32_t k = n - i < 32 ? n - i : 32;
        MLINK_LOCK();
        mlinkEp->ingress(d + i, k, now);
        MLINK_UNLOCK();
    }
}

uint16_t MlinkSerialOut(uint8_t *d, uint16_t max)
{
    if (!mlinkEp)
        return 0;
    MLINK_LOCK();
    uint16_t n = mlinkEp->egressRead(d, max);
    MLINK_UNLOCK();
    return n;
}

uint8_t ICACHE_RAM_ATTR MlinkBuildUplink(uint8_t *pkt, const uint8_t *rcBlock)
{
    memcpy(pkt, rcBlock, 11);
    MLINK_LOCK();
    // plan the next frame from the backlogs (same rule as mlsim): the uplink sized to what we have, capped at half
    // the airtime when the air side is busy too; the downlink gets the rest
    const uint32_t own = mlinkEp->backlogBytes(), peer = mlinkEp->peerBacklog;
    uint32_t upNext = upMinLen;
    if (own)
    {
        uint32_t want = upMinLen + own + 3 * (own / 200 + 1);
        uint32_t cap = peer ? upShareCap : upCap;
        upNext = want < cap ? want : cap;
        if (upNext < upMinLen)
            upNext = upMinLen;
    }
    const uint8_t gNext = grantFor[upNext];
    // this frame's uplink must fit the grant announced last frame
    uint16_t len = mlinkEp->buildPacket(pkt, upMaxFor[txCurGrant], millis(), gNext);
    txCurGrant = gNext;
    MLINK_UNLOCK();
    MlinkCrcSet(pkt, len);
    return (uint8_t)len;
}

uint8_t ICACHE_RAM_ATTR MlinkBuildDownlink(uint8_t *pkt, const uint8_t *linkStats4)
{
    pkt[0] = PACKET_TYPE_LINKSTATS | 0x80; // marker bit: MLINK downlink
    memcpy(pkt + 1, linkStats4, 4);
    MLINK_LOCK();
    uint16_t len = mlinkEp->buildPacket(pkt, rxGrantThis ? rxGrantThis : maxLen, millis());
    MLINK_UNLOCK();
    if (len == OTA8_PACKET_SIZE)
    {
        // 13 B means "standard ELRS packet" on the air; pad with an END chunk
        pkt[len - 2] = MLINK_CHUNK_END;
        len++;
    }
    MlinkCrcSet(pkt, len);
    return (uint8_t)len;
}

void ICACHE_RAM_ATTR MlinkOnPacket(const uint8_t *pkt, uint8_t len)
{
    MLINK_LOCK();
    mlinkEp->onPacket(pkt, len, millis());
    if (!mlinkEp->isGround())
    {
        rxAnnGrant = mlinkEp->lastGrant; // the grant for the next frame
        rxAnnValid = true;
    }
    MLINK_UNLOCK();
}

void MlinkFlowTick(uint8_t rssi, uint8_t remRssi)
{
    if (!mlinkEp)
        return;
    MLINK_LOCK();
    mlinkEp->flowRssi = rssi;
    mlinkEp->flowRemRssi = remRssi;
    mlinkEp->flowTick(millis());
    MLINK_UNLOCK();
}

uint32_t MlinkRelBacklog()
{
    MLINK_LOCK();
    uint32_t b = mlinkEp ? mlinkEp->relBacklog() : 0;
    MLINK_UNLOCK();
    return b;
}
#endif
