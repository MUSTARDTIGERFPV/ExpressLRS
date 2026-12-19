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
#if defined(PLATFORM_ESP32)
#include <esp_attr.h>
// Without targets.h, Arduino-ESP32 expands ICACHE_RAM_ATTR to empty because CONFIG_ARDUINO_ISR_IRAM is unset
// (timer and GPIO ISRs are registered with intr_alloc_flags = 0). Classic ESP32 TX only has ~2.9 KB of free IRAM0
// (shared with BLE), and -DBENCH_STATS adds ~0.9 KB more; MLINK_IRAM keeps tiny leaf ISR helpers in IRAM on all
// targets, while MLINK_IRAM_RX puts larger helpers (whose callers MlinkBuild*/MlinkOnPacket already reside in flash
// on TX) into IRAM only on RX (~35 KB free IRAM0).
#define MLINK_IRAM IRAM_ATTR
#if defined(TARGET_TX)
#define MLINK_IRAM_RX
#else
#define MLINK_IRAM_RX IRAM_ATTR
#endif
#else
#define MLINK_IRAM ICACHE_RAM_ATTR
#define MLINK_IRAM_RX ICACHE_RAM_ATTR
#endif

bool OtaIsMlink = false;
MlinkEndpoint *mlinkEp = nullptr;

static portMUX_TYPE mlinkMux = portMUX_INITIALIZER_UNLOCKED;
#define MLINK_LOCK() portENTER_CRITICAL_SAFE(&mlinkMux)
#define MLINK_UNLOCK() portEXIT_CRITICAL_SAFE(&mlinkMux)

// ---------------- frame mode ----------------
// One timer interval = one frame = [uplink][downlink]. The uplink of frame k announces the downlink grant G of frame
// k+1 (the endpoint's grant byte); the grant fixes where the RX's downlink starts:
//   dlStart(G) = frame - GUARD - ToA(G)              (from the uplink's air start)
//   upMax(G)   = longest uplink ending TURN before dlStart(G)
// An RX that missed the announcement uses gDef, the grant that is safe for the longest uplink the TX ever sends, so
// a lost uplink costs at most that frame's slot size, never a collision.
// Tables for every MLINK rate are built in task context (float ToA); ISRs only switch the pointer.
// downlink ends this long before the next uplink's air start. The TX stops listening when its timer fires, ~450 us
// before that (hop SPI + build + TX startup), so the real margin is GUARD - 450: 700 left ~250 us and long downlinks
// at the end of a frame were cut off (LQ ~55% at SF5/812k with 128 B packets).
#define MLINK_GUARD_US 1500
#define MLINK_TURN_US 1000     // uplink end -> downlink start (RX packet processing, then build + SPI + TX startup)
#define MLINK_TOCK_LEAD_US 300 // RX tock (hop, nonce) this long before the next uplink starts
#define MLINK_DL_LATENCY_US 850 // RX tick -> downlink on air (build, SPI write of up to 192 B, TX startup)
#define MLINK_MAX_RATES 6
#define MLINK_TAB_LEN (MLINK_MAX_AIR_LEN + 1)

// ---------------- per-packet coding rate ----------------
// On a rate configured with a long-interleaver CR both radios always receive in that mode: an SX1280 set to LI 4/8
// decodes an explicit-header plain-CR packet too (not the other way round, bench 2026-11-25). On plain 4/7 rungs
// (M12/M20), standard LoRa explicit header carries plain 4/5 directly. Each sender picks per packet: plain (more
// payload per airtime) while its packets get through, configured CR when they don't. Plain packets carry a flag
// (uplink byte 0 bit 7, downlink byte 0 bit 6) so the receiver knows their time on air.
// All grants/slots stay in configured-CR lengths; a plain packet just fits more bytes in the same airtime.
#ifndef MLINK_PCR
#define MLINK_PCR 2 // 0 = configured CR only, 1 = always plain (bench), 2 = adaptive
#endif
#ifndef MLINK_PCR_CR
#define MLINK_PCR_CR 2 // plain CR on LI rungs: 1..4 = 4/5..4/8 (4/6 bench-verified; verify 1=4/5 on silicon before switching default)
#endif
#ifndef MLINK_PCR_CR_FAST
#define MLINK_PCR_CR_FAST 1 // plain CR on plain 4/7 rungs (M12/M20): 4/5
#endif
#ifndef MLINK_PCR_PROBE_MS
#define MLINK_PCR_PROBE_MS 1000 // while LI: probe plain this often; doubles (to 32x) each time the probe says stay LI
#endif
#ifndef MLINK_PCR_PROBE_PKTS
#define MLINK_PCR_PROBE_PKTS 8
#endif

struct MlinkRateTab
{
    bool valid;
    bool li;              // configured CR is a long-interleaver one (selects LI ToA formula)
    uint8_t pcrCr;        // plain CR code used by per-packet CR (0 = disabled, 1..4 = 4/5..4/8)
    uint8_t rateIdx, enumRate, maxLen;
    uint8_t sf, preamble; // modulation, kept for bench timing
    uint8_t cr;           // configured CR 1..4 (LI: depth index, 4 = 4/8)
    uint8_t preQ;         // preamble + fixed symbols, in quarter symbols
    uint32_t tsNs;        // symbol time
    uint32_t guardUs;     // end-of-frame guard: at least 4 symbols
    uint32_t bwHz;
    uint32_t frameUs;
    uint8_t upMaxFor[MLINK_TAB_LEN]; // by grant
    uint8_t grantFor[MLINK_TAB_LEN]; // by uplink length: largest grant that still lets this uplink through
    uint8_t plainFit[MLINK_TAB_LEN]; // by configured-CR length: longest plain packet with no more airtime
    uint8_t liEq[MLINK_TAB_LEN];     // by plain length: shortest configured-CR length with at least its airtime
    uint8_t gDef, gBusy, upCap, upShareCap;
    uint16_t rPm;          // plain/configured bytes per airtime, x1000
    uint16_t segGround, segAir;
};

// time on air (us), integer (ISR): same formula as mlinkToaUs (explicit header, LoRa CRC off), to within 1 us
static uint32_t MLINK_IRAM_RX toaUs(const MlinkRateTab *t, uint16_t pl, bool plain)
{
    const int32_t sf = t->sf;
    int32_t nsym;
    if (t->li && !plain)
    {
        // the long-interleaver symbol count differs per chip family (mlink_toa.h has the formulas and sources)
        const int32_t d = t->cr == 4 ? 8 : t->cr == 2 ? 6 : 5;
#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
        nsym = mlinkLiSymbolsLr(sf, pl, d, true, false);
#else
        nsym = mlinkLiSymbolsSx128x(sf, pl, d, true, false);
#endif
    }
    else
    {
        const int32_t cr = (plain && t->pcrCr) ? t->pcrCr : t->cr;
        nsym = 8 + (int32_t)mlinkCeilDiv(8 * pl - 4 * sf + 20 + (sf >= 7 ? 8 : 0), 4 * sf) * (cr + 4);
    }
    return (uint32_t)(((uint64_t)(t->preQ + 4 * nsym) * t->tsNs + 2000) / 4000);
}
static MlinkRateTab tabs[MLINK_MAX_RATES];
static MlinkRateTab *cur = &tabs[0];
static const uint8_t upMinLen = 11 + 4 + 2; // ground header + CRC
static uint8_t txCurGrant = 0;
static volatile bool peerNeedFullGrant = false; // RX holds an unacked segment larger than gBusy (downlink bit 3)
static volatile bool peerCap1625 = false;       // RX advertises 1625 kHz LoRa support (downlink bit 2; SX1280 only)
static uint8_t txThisGrant = 0;             // TX: grant of the frame whose uplink was just built (bench)              // TX: grant announced for the current frame
static volatile uint8_t rxAnnGrant = 0;
static volatile bool rxAnnValid = false;
static bool rxGrantDef = false;             // RX: this frame's grant is the default (announcement missed), bench tag
static uint8_t rxGrantThis = 0;             // RX: grant for the current frame (set at the previous tick)
static bool epIsGround = false;
// rate switch: TX schedules, RX follows (both at the same nonce)
static volatile int16_t swRate = -1;  // pending target rate index
static volatile uint8_t swNonce = 0;  // switch takes effect for the frame with (nonce & 0xFF) == swNonce
static volatile uint32_t swSched = 0, swIgnored = 0, swApplied = 0;
volatile uint32_t benchDlSlot[4], benchDlCls[8]; // [0..3] RX sent, [4..7] TX received, by got*2 + defaultSlot // bench: downlinks sent (RX) [announced, default] / received (TX) [announced, default]
// per-packet CR policy (this end's packets). Plain carries rPm/1000 times the bytes per airtime, so it wins while
// (1 - Lp) * r > (1 - Ll): Lp/Ll = loss of our plain/LI packets, from the peer's "got your last" bit (a frame with no
// peer packet tells us nothing and is skipped). While LI, Lp goes stale: every probe interval we send a few plain
// packets to refresh it; the interval doubles while probes keep saying LI. This needs no loss threshold, and covers
// a weak link too (LI's coding gain shows up as a lower Ll).
static uint16_t pcrLp = 0, pcrLl = 0; // per mille, EWMA
static bool pcrLi = false;            // mode: sending in the configured (LI) CR
static uint8_t pcrProbeLeft = 0;
static uint32_t pcrProbeAt = 0, pcrProbeMs = MLINK_PCR_PROBE_MS;
static bool pcrLastPlain = false;     // the packet just built
static bool pcrAwait = false;         // no peer packet yet since we built our last one
static bool pcrHeard = false;         // a peer packet arrived since the rate was selected
static volatile uint32_t pcrTxPlain = 0, pcrTxLi = 0, pcrRxPlain = 0, pcrRxLi = 0, pcrToLi = 0, pcrRxBytes = 0, pcrFbLost = 0, pcrSentMiss = 0;

static bool MLINK_IRAM_RX pcrPlainNext()
{
#if MLINK_PCR == 0
    return false;
#elif MLINK_PCR == 1
    return cur->pcrCr != 0;
#else
    if (!cur->pcrCr)
        return false;
    if (!pcrLi)
        return true;
    if (!pcrProbeLeft && (int32_t)(millis() - pcrProbeAt) >= 0)
        pcrProbeLeft = MLINK_PCR_PROBE_PKTS;
    if (pcrProbeLeft)
    {
        pcrProbeLeft--;
        return true;
    }
    return false;
#endif
}

static inline uint16_t pcrEw(uint16_t v, bool lost, uint8_t shift)
{
    const int32_t d = (lost ? 1000 : 0) - (int32_t)v;
    return (uint16_t)((int32_t)v + (d >= 0 ? (d + (1 << shift) - 1) >> shift : -((-d) >> shift)));
}

// a peer packet arrived carrying its "got your last packet" bit for our previous one (the packet built last)
static void MLINK_IRAM_RX pcrFeedback(bool got, uint32_t nowMs)
{
    if (!got)
        pcrFbLost++;
    if (!cur->pcrCr)
        return;
    if (pcrLastPlain)
    {
        pcrLp = pcrEw(pcrLp, !got, pcrLi ? 2 : 4); // probes: fast, the estimate is stale
        if (!pcrLi)
            pcrLl -= pcrLl >> 6; // LI unused: forget its old loss slowly, so it gets tried again
    }
    else
        pcrLl = pcrEw(pcrLl, !got, 4);
    const uint32_t gp = (uint32_t)(1000 - pcrLp) * cur->rPm, gl = (uint32_t)(1000 - pcrLl) * 1000u;
    if (!pcrLi)
    {
        if (gp < gl - gl / 32)
        {
            pcrLi = true;
            pcrToLi++;
            pcrProbeMs = MLINK_PCR_PROBE_MS;
            pcrProbeAt = nowMs + pcrProbeMs;
        }
    }
    else if (pcrLastPlain && !pcrProbeLeft)
    {
        // a probe just finished
        if (gp > gl + gl / 32)
            pcrLi = false;
        else
        {
            pcrProbeMs = pcrProbeMs < 32u * MLINK_PCR_PROBE_MS ? pcrProbeMs * 2 : pcrProbeMs;
            pcrProbeAt = nowMs + pcrProbeMs;
        }
    }
}

// called right before building our next packet. MLINK_PCR_SILENT_LOSS: a frame with no peer packet at all counts as
// a loss of ours. Off: that was a workaround for downlinks lost after a missed uplink (the Gemini radio choice, fixed
// in rx_main); with it on, bursts on the downlink alone push the TX's uplinks to LI for nothing.
#ifndef MLINK_PCR_SILENT_LOSS
#define MLINK_PCR_SILENT_LOSS 0
#endif
static void MLINK_IRAM_RX pcrBeforeBuild(uint32_t nowMs)
{
    if (MLINK_PCR_SILENT_LOSS && pcrAwait && pcrHeard)
        pcrFeedback(false, nowMs);
    else if (pcrLi && pcrAwait && pcrLastPlain && !pcrProbeLeft && (int32_t)(nowMs - pcrProbeAt) >= 0)
    {
        // Feedback for the final plain probe packet never arrived: back off instead of immediately re-probing.
        pcrProbeMs = pcrProbeMs < 32u * MLINK_PCR_PROBE_MS ? pcrProbeMs * 2 : pcrProbeMs;
        pcrProbeAt = nowMs + pcrProbeMs;
    }
    pcrAwait = true;
}

MlinkPcrStats MlinkPcrStatsGet() { return MlinkPcrStats{pcrTxPlain, pcrTxLi, pcrRxPlain, pcrRxLi, pcrToLi, pcrLp, pcrLl, pcrLi, pcrProbeMs, pcrRxBytes, pcrFbLost, pcrSentMiss}; }
uint8_t MLINK_IRAM MlinkPktCr() { return pcrLastPlain ? cur->pcrCr : 0; }

// ---------------- multi-radio mode ----------------
// Off: one frequency (both radios receive it). Redundancy: every packet on both frequencies (Gemini). Speed: packet A
// on the primary frequency, packet B on the second one, same slot (about twice the capacity). The TX decides and
// announces its effective mode in every uplink (byte 0 bits 6..5); the RX follows from its next hop. In every mode
// one radio at each end stays on the primary frequency, so a change (or a mismatch before connecting) never loses
// the link. Both ends need two radios, otherwise the effective mode is Off.
#ifndef MLINK_MR_DEFAULT
#define MLINK_MR_DEFAULT MLINK_MR_REDUNDANCY
#endif
static volatile uint8_t mrReq = MLINK_MR_DEFAULT; // TX: requested; RX: as announced by the TX
static volatile bool mrLocalDual = false, mrPeerDual = true;
static volatile uint32_t mrRxB = 0, mrTxB = 0;   // B packets received / sent (bench)
void MlinkMrInit(bool localDual) { mrLocalDual = localDual; }
void MLINK_IRAM MlinkMrSetPeerDual(bool peerDual) { mrPeerDual = peerDual; }
void MlinkMrRequest(uint8_t mode) { if (mode <= MLINK_MR_SPEED) mrReq = mode; }
uint8_t MLINK_IRAM MlinkMrMode() { return (mrLocalDual && mrPeerDual && mrReq <= MLINK_MR_SPEED) ? mrReq : MLINK_MR_OFF; }
uint8_t MlinkMrRequested() { return mrReq; }
MlinkMrStats MlinkMrStatsGet() { return MlinkMrStats{MlinkMrMode(), mrReq, mrTxB, mrRxB}; }

// pad two packets to the same length (END chunk + zeros after the shorter body): one TXnb sends both
static uint16_t ICACHE_RAM_ATTR mrEqualize(uint8_t *a, uint16_t la, uint8_t *b, uint16_t lb)
{
    const uint16_t l = la > lb ? la : lb;
    if (la < l)
        memset(a + la - 2, 0, l - la + 2);
    if (lb < l)
        memset(b + lb - 2, 0, l - lb + 2);
    return l;
}

void MlinkInit(bool isGround)
{
    // the endpoint's windows/tables rely on zeroed state (as static objects get on the host): calloc + placement new
    if (!mlinkEp)
    {
        void *mem = calloc(1, sizeof(MlinkEndpoint));
        if (mem) // out of heap: MLINK stays off (every entry point checks mlinkEp) instead of crashing at boot
        {
            mlinkEp = new (mem) MlinkEndpoint(isGround);
            uint8_t s;
            do
                s = (uint8_t)esp_random();
            while (!s);
            mlinkEp->setSession(s);
        }
    }
    epIsGround = isGround;
}

static MlinkRateTab *MLINK_IRAM_RX findTab(uint8_t rateIdx)
{
    for (auto &t : tabs)
        if (t.valid && t.rateIdx == rateIdx)
            return &t;
    return nullptr;
}

static MlinkRateTab *MLINK_IRAM_RX findTabByEnum(uint8_t enumRate)
{
    for (auto &t : tabs)
        if (t.valid && t.enumRate == enumRate)
            return &t;
    return nullptr;
}

void MlinkPrepareRate(uint8_t rateIdx, uint8_t enumRate, uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t len, uint32_t frame, uint32_t bwHz)
{
    if (len > MLINK_MAX_AIR_LEN)
        len = MLINK_MAX_AIR_LEN;
    const bool isLi = crLi >= 0x05;
    const uint8_t crVal = crLi == 0x07 ? 4 : crLi == 0x06 ? 2 : crLi == 0x05 ? 1 : crLi;
    const uint8_t pcrVal = isLi ? (uint8_t)MLINK_PCR_CR : (crVal > MLINK_PCR_CR_FAST ? (uint8_t)MLINK_PCR_CR_FAST : 0);
    MlinkRateTab *dst = findTab(rateIdx);
    if (dst && dst->valid && dst->enumRate == enumRate && dst->sf == sf && dst->li == isLi && dst->cr == crVal &&
        dst->pcrCr == pcrVal && dst->preamble == preamble && dst->maxLen == len && dst->frameUs == frame && dst->bwHz == bwHz)
        return; // already prepared with identical parameters; avoid overwriting while ISRs read cur
    if (!dst)
        for (auto &x : tabs)
            if (!x.valid) { dst = &x; break; }
    if (!dst)
        return;
    MlinkRateTab *t = dst;
    MlinkRateTab staging{};
    if (dst->valid)
        t = &staging;
    // ELRS LoRa CR codes (SX1280, LR11xx and LR2021 share them): 0x01..0x04 = 4/5..4/8, 0x05/0x06/0x07 = LI 4/5, 4/6, 4/8
    t->li = isLi;
    t->cr = crVal;
    t->pcrCr = pcrVal;
    t->rateIdx = rateIdx;
    t->enumRate = enumRate;
    t->maxLen = len;
    t->sf = sf;
    t->preamble = preamble;
    t->preQ = (uint8_t)(4 * preamble + (sf <= 6 ? 25 : 17)); // SX128x and LR11xx (SWDR001): +6.25 symbols at SF5/6, +4.25 above
    t->tsNs = (uint32_t)((((uint64_t)1 << sf) * 1000000000ull + bwHz / 2) / bwHz);
    t->bwHz = bwHz;
    t->frameUs = frame;
    {
        const uint32_t ts = (uint32_t)(((uint64_t)1 << sf) * 1000000ull / bwHz);
        t->guardUs = 4 * ts > MLINK_GUARD_US ? 4 * ts : MLINK_GUARD_US;
    }
    // task context only: ISRs use the byte tables below and toaUs()
    uint32_t toa[MLINK_TAB_LEN], tp[MLINK_TAB_LEN]; // configured CR, plain CR
    for (uint16_t l = 0; l < MLINK_TAB_LEN; l++)
    {
        toa[l] = toaUs(t, l, false);
        tp[l] = toaUs(t, l, true);
    }
    // both monotonic in length: two pointers
    for (uint16_t L = 0, P = 0; L < MLINK_TAB_LEN; L++)
    {
        while (P < len && tp[P + 1] <= toa[L])
            P++;
        t->plainFit[L] = t->pcrCr ? (uint8_t)P : (uint8_t)(L < len ? L : len);
    }
    for (uint16_t L = 0, Q = 1; L < MLINK_TAB_LEN; L++)
    {
        while (Q < len && toa[Q] < tp[L])
            Q++;
        t->liEq[L] = t->pcrCr ? (uint8_t)Q : (uint8_t)(L < len ? L : len);
    }
    const uint8_t gMin = (uint8_t)(5 + 4 + 2 + 3); // air header + CRC + a little body
    for (uint16_t G = 0; G <= len; G++)
    {
        int32_t dlStart = (int32_t)frame - (int32_t)t->guardUs - (int32_t)toa[G];
        uint8_t best = 0;
        for (uint16_t L = 1; L <= len; L++)
            if ((int32_t)toa[L] + MLINK_TURN_US <= dlStart)
                best = (uint8_t)L;
        t->upMaxFor[G] = best;
    }
    for (uint16_t L = 0; L <= len; L++)
    {
        uint8_t g = 0;
        for (uint16_t G = gMin; G <= len; G++)
            if (t->upMaxFor[G] >= L)
                g = (uint8_t)G;
        t->grantFor[L] = g;
    }
    // longest uplink the TX may ever send: it must leave room for at least the minimum downlink
    t->upCap = t->upMaxFor[gMin] < len ? t->upMaxFor[gMin] : len;
    t->gDef = t->grantFor[t->upCap];
    // when both ends are busy the uplink gets at most half of the frame's airtime
    t->upShareCap = upMinLen;
    for (uint16_t L = upMinLen; L <= t->upCap; L++)
        if (toa[L] <= (frame - t->guardUs - MLINK_TURN_US) / 2)
            t->upShareCap = (uint8_t)L;
    const uint8_t gBusy = t->grantFor[t->upShareCap];
    t->gBusy = gBusy;
    t->segGround = (uint16_t)(t->upShareCap > upMinLen + 4 ? t->upShareCap - upMinLen : 4);
    t->segAir = (uint16_t)(gBusy > 15 ? gBusy - 5 - 4 - 2 : 4);
    const uint16_t ref = len < 96 ? len : 96;
    t->rPm = (t->pcrCr && ref) ? (uint16_t)(t->plainFit[ref] * 1000u / ref) : 1000;
    t->valid = true;
    if (t != dst)
    {
        MLINK_LOCK();
        *dst = *t;
        MLINK_UNLOCK();
    }
}

// Per-rate segment cap, bounded by the slowest rung's unshared (full-frame) body so any segment already in flight
// during a step-down can still be retransmitted in a single yielded frame without fragmenting sequence numbers.
static uint16_t MLINK_IRAM_RX segMaxForTab(const MlinkRateTab *t)
{
    uint16_t s = (t && t->valid) ? (epIsGround ? t->segGround : t->segAir) : 0;
    if (!s)
        return 0;
    for (const auto &x : tabs)
    {
        if (!x.valid)
            continue;
        const uint16_t unshared = epIsGround
            ? (uint16_t)(x.upCap > upMinLen + 4 ? x.upCap - upMinLen : 4)
            : (uint16_t)(x.grantFor[upMinLen] > 15 ? x.grantFor[upMinLen] - 11 : 4);
        if (unshared < s)
            s = unshared;
    }
    return s;
}

static void MLINK_IRAM_RX applySegMaxLocked(const MlinkRateTab *t)
{
    if (mlinkEp)
        mlinkEp->pol.segMax = segMaxForTab(t);
}

static void applySegMax()
{
    MLINK_LOCK();
    applySegMaxLocked(cur);
    MLINK_UNLOCK();
}

void MLINK_IRAM_RX MlinkSelectRate(uint8_t rateIdx)
{
    MLINK_LOCK();
    MlinkRateTab *t = findTab(rateIdx);
    if (!t)
    {
        MLINK_UNLOCK();
        return;
    }
    cur = t;
    // per-packet CR: start each rate fresh (plain, no loss history)
    pcrLp = pcrLl = 0;
    pcrLi = false;
    pcrProbeLeft = 0;
    pcrHeard = pcrAwait = false;
    // grants of the old rate mean nothing in the new one: both ends start the new rate with its default slot
    txCurGrant = t->gDef;
    rxAnnValid = false;
    rxGrantThis = t->gDef;
    peerNeedFullGrant = false;
    applySegMaxLocked(t);
    MLINK_UNLOCK();
}

void MlinkSetAirParams(uint8_t rateIdx, uint8_t enumRate, uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t len, uint32_t frame, uint32_t bwHz)
{
    MlinkPrepareRate(rateIdx, enumRate, sf, crLi, preamble, len, frame, bwHz);
    MlinkSelectRate(rateIdx);
    applySegMax();
    // a rate set from outside a switch (rendezvous, reconnect) cancels any pending one
#if defined(MLINK_BENCH_NO_CANCEL)
    swRate = -1; // bench A/B: the old behavior, the announcement keeps riding the uplinks
#else
    MlinkCancelSwitch();
#endif
}

void MLINK_IRAM_RX MlinkCancelSwitch()
{
#if defined(MLINK_BENCH_NO_CANCEL)
    return;
#endif
    // drop the pending switch and its announcement with it: a stale 'R' still riding the uplinks would make the RX
    // switch alone after the next connect
    MLINK_LOCK();
    swRate = -1;
    if (mlinkEp && mlinkEp->ctrlOutLen && mlinkEp->ctrlOut[0] == 'R')
        mlinkEp->ctrlOutLen = 0;
    applySegMaxLocked(cur);
    MLINK_UNLOCK();
}

static volatile bool txLastSync = false; // the last uplink was no MLINK packet (a SYNC, or none at all)
bool MLINK_IRAM MlinkPeerSupports1625() { return peerCap1625; }
void MlinkResetPeerCaps() { peerCap1625 = false; peerNeedFullGrant = false; }
bool MLINK_IRAM MlinkLastUplinkNotMlink() { return txLastSync; }

void MLINK_IRAM_RX MlinkTxSkipped()
{
    // like a SYNC: the RX hears no announcement, so it uses gDef next frame, and its next "got your last" is not about
    // our last MLINK packet (the previous downlink answered that one already)
    MLINK_LOCK();
    txCurGrant = cur->gDef;
    txLastSync = true;
    MLINK_UNLOCK();
}

uint8_t MLINK_IRAM_RX MlinkSyncPadLen()
{
    // a SYNC carries no announcement: the RX will use gDef next frame, so must we. Padded to the frame's uplink
    // window on purpose: a 14 B SYNC (2026-12-02 bench, AX12 -> SuperP) left the RX tentative at LQ ~5 for minutes,
    // it never locked. The RX's acquisition depends on the SYNC's length (the phase error after a SYNC is the frame
    // minus its ToA); shortening it needs that reworked first.
    MLINK_LOCK();
    const uint8_t l = cur->upMaxFor[txCurGrant];
    txCurGrant = cur->gDef;
    txLastSync = true;
    MLINK_UNLOCK();
    return l < 14 ? 14 : l;
}

int32_t MLINK_IRAM_RX MlinkPfdSlackUs(uint8_t rxLen, bool plain)
{
    // tock = next uplink start - TOCK_LEAD; the uplink started ToA(len) before RX_DONE
    return (int32_t)cur->frameUs - (int32_t)toaUs(cur, rxLen, plain) - MLINK_TOCK_LEAD_US;
}

uint32_t MLINK_IRAM_RX MlinkRxNextTickOffsetUs()
{
    // called at the tick of frame k, after the downlink went out: plan frame k+1 (uplink k carried its grant)
    MLINK_LOCK();
    rxGrantThis = rxAnnValid ? rxAnnGrant : cur->gDef;
    rxGrantDef = !rxAnnValid;
    rxAnnValid = false;
    if (rxGrantThis > cur->maxLen || rxGrantThis < 14)
        rxGrantThis = cur->gDef;
    // tick offset from the tock: tock is TOCK_LEAD before the uplink, the downlink goes on air DL_LATENCY after the tick.
    // Speed mode builds and writes two packets over SPI per tick, adding ~100-150 us before TX_START.
    int32_t dlStart = (int32_t)cur->frameUs - (int32_t)cur->guardUs - (int32_t)toaUs(cur, rxGrantThis, false);
    MLINK_UNLOCK();
    const int32_t lat = (MlinkMrMode() == MLINK_MR_SPEED) ? (MLINK_DL_LATENCY_US + 100) : MLINK_DL_LATENCY_US;
    int32_t off = dlStart + MLINK_TOCK_LEAD_US - lat;
    return off > 1000 ? (uint32_t)off : 1000;
}

uint32_t MLINK_IRAM_RX MlinkToaUs(uint8_t len, bool plain) { return toaUs(cur, len, plain); }
uint8_t MlinkMaxLen() { return cur->maxLen; }
uint32_t MLINK_IRAM MlinkFrameUs() { return cur->frameUs; }
uint32_t MLINK_IRAM_RX MlinkSymUs() { return (cur->tsNs + 500) / 1000; }

// ---------------- rate switching ----------------
// The TX announces "rate r from the frame whose nonce&0xFF is n" in a control chunk in every uplink until then.
bool MlinkTxScheduleSwitch(uint8_t rateIdx, uint32_t nonceNow, uint8_t inFrames)
{
    MlinkRateTab *t = findTab(rateIdx);
    if (!mlinkEp || !t)
        return false;
    if (inFrames < 1)
        inFrames = 1;
    else if (inFrames > 100)
        inFrames = 100; // keep strictly < 128 for wrap-safe signed diff in MlinkSwitchDue()
    MLINK_LOCK();
    if (swRate >= 0)
    {
        MLINK_UNLOCK();
        return false;
    }
    const uint8_t n = (uint8_t)(nonceNow + inFrames);
    mlinkEp->ctrlOut[0] = 'R';
    // Send canonical enum_rate on the wire so cross-chip TX/RX (e.g. LR1121 <-> SX1280) map to their own table index
    mlinkEp->ctrlOut[1] = t->enumRate;
    mlinkEp->ctrlOut[2] = n;
    mlinkEp->ctrlOutLen = 3;
    swNonce = n;
    swRate = rateIdx;
    swSched++;
    // Pre-shrink segment size toward the target rung during the announcement window when stepping down.
    const uint16_t tgtSeg = segMaxForTab(t);
    if (tgtSeg && (!mlinkEp->pol.segMax || tgtSeg < mlinkEp->pol.segMax))
        mlinkEp->pol.segMax = tgtSeg;
    MLINK_UNLOCK();
    return true;
}

int16_t MLINK_IRAM_RX MlinkSwitchDue(uint32_t nonce)
{
    // nonce = the frame about to start; returns the rate to switch to now, or -1.
    // Signed wrap-safe comparison so a skipped nonce (e.g. during config commit) fires instead of wedging 255 frames.
    MLINK_LOCK();
    if (swRate < 0 || (int8_t)((uint8_t)nonce - swNonce) < 0)
    {
        MLINK_UNLOCK();
        return -1;
    }
    int16_t r = swRate;
    swRate = -1;
    swApplied++;
    if (mlinkEp && mlinkEp->ctrlOutLen && mlinkEp->ctrlOut[0] == 'R')
        mlinkEp->ctrlOutLen = 0;
    applySegMaxLocked(cur);
    MLINK_UNLOCK();
    return r;
}

int16_t MLINK_IRAM MlinkPendingSwitch() { return swRate; }
MlinkSwStats MlinkSwitchStats() { return MlinkSwStats{swSched, swIgnored, swApplied, swRate, swNonce}; }

// bench loss injection (TX): uplinks are not transmitted / downlinks discarded with this probability
static volatile uint8_t injLossPct = 0;
[[maybe_unused]] static uint32_t injRng = 0x12345678; // unused in a release build (no loss injection)
bool MLINK_IRAM_RX MlinkInjectLoss()
{
#if !MLINK_LOCAL_CMDS
    return false;
#else
    if (mlinkEp && mlinkEp->localLossCmd >= 0)
    {
        injLossPct = (uint8_t)mlinkEp->localLossCmd;
        mlinkEp->localLossCmd = -1;
    }
    if (!injLossPct)
        return false;
    injRng ^= injRng << 13; injRng ^= injRng >> 17; injRng ^= injRng << 5; // xorshift32, no float in ISRs
    return (injRng % 100) < injLossPct;
#endif
}
uint8_t MlinkInjectedLossPct() { return injLossPct; }

#if defined(MLINK_BENCH_BURST)
#include "esp_timer.h"
#include "SX1280Driver.h"
extern SX1280Driver Radio;
// time from TXnb() to the first preamble symbol on the air (TX startup, measured ~300-450 us on the SuperP)
#ifndef MLINK_BENCH_TXSTART_US
#define MLINK_BENCH_TXSTART_US 350
#endif
#if !defined(MLINK_BENCH_LINKRADIO) || MLINK_BENCH_LINKRADIO == 1
#define BURST_RADIO SX12XX_Radio_2
#else
#define BURST_RADIO SX12XX_Radio_1
#endif
static volatile uint32_t burstUs = 0, burstCount = 0;
static volatile uint8_t burstPct = 0;
static esp_timer_handle_t tOn = nullptr, tOff = nullptr;
static volatile bool burstActive = false;
static void burstOff(void *)
{
    burstActive = false;
    Radio.BenchCwOff(BURST_RADIO);
}
static void burstOn(void *)
{
    burstActive = true;
    Radio.BenchCwOn(BURST_RADIO);
    esp_timer_start_once(tOff, burstUs);
    burstCount++;
}
uint32_t MlinkBenchBurstCount() { return burstCount; }
void MlinkBenchBurstStop()
{
#if !defined(MLINK_BENCH_BURST_DL)
    // uplink done: an uplink burst must never outlive its packet (esp_timer callbacks run in a task and can be ms
    // late; a late burst-off sat on the downlink and hid exactly the feedback that said the uplink was hit)
    if (tOn)
        esp_timer_stop(tOn);
    if (burstActive)
    {
        if (tOff)
            esp_timer_stop(tOff);
        burstOff(nullptr);
    }
#endif
}
uint32_t MlinkBenchBurstUs() { return burstUs; }
void MlinkBenchBurstArm(uint8_t len)
{
#if defined(MLINK_BENCH_LINK_RAW)
    // bench: link radio turned down, burst radio at full power, so the burst always arrives stronger than the link
    Radio.BenchSetPower(BURST_RADIO == SX12XX_Radio_1 ? SX12XX_Radio_2 : SX12XX_Radio_1, MLINK_BENCH_LINK_RAW);
    Radio.BenchSetPower(BURST_RADIO, 31);
#endif
#if MLINK_LOCAL_CMDS
    if (mlinkEp && mlinkEp->localBurstPct >= 0)
    {
        burstUs = mlinkEp->localBurstUs;
        burstPct = mlinkEp->localBurstPct;
        mlinkEp->localBurstPct = -1;
    }
#endif
    if (!burstUs || !burstPct)
        return;
    if (!tOn)
    {
        esp_timer_create_args_t a = {};
        a.callback = burstOn; a.name = "bOn";
        esp_timer_create(&a, &tOn);
        a.callback = burstOff; a.name = "bOff";
        esp_timer_create(&a, &tOff);
    }
    injRng ^= injRng << 13; injRng ^= injRng >> 17; injRng ^= injRng << 5;
    if ((injRng % 100) >= burstPct)
        return;
    // payload window on the air: after preamble + sync (+2 symbols margin), the burst must end before the packet ends
    const uint32_t tsUs = (uint32_t)(((uint64_t)1 << cur->sf) * 1000000ull / cur->bwHz);
    const uint32_t preUs = (cur->preamble + (cur->sf <= 6 ? 7 : 5) + 2) * tsUs;
#if defined(MLINK_BENCH_BURST_DL)
    // aim at this frame's downlink slot instead (the TX's link radio receives it; the burst radio is on the same
    // board, like a co-located transmitter at the ground station). The RX pads downlinks to the slot (PADDN).
    (void)len;
    const uint32_t winLo = cur->frameUs - cur->guardUs - toaUs(cur, txThisGrant, false) + preUs;
    const uint32_t winHi = cur->frameUs - cur->guardUs - tsUs;
#else
    // end a symbol + 300 us before the packet does (TX start latency is only estimated)
    const uint32_t winLo = preUs, winHi = MlinkToaUs(len, pcrLastPlain) - tsUs - 300;
#endif
    if (winHi <= winLo + burstUs + tsUs)
        return;
    const uint32_t span = winHi - winLo - burstUs;
    injRng ^= injRng << 13; injRng ^= injRng >> 17; injRng ^= injRng << 5;
    const uint32_t start = MLINK_BENCH_TXSTART_US + winLo + (injRng % span);
    esp_timer_stop(tOn);
    esp_timer_start_once(tOn, start);
}
#endif

int16_t MlinkTakeLocalRateCmd()
{
    if (!mlinkEp)
        return -2;
    MLINK_LOCK();
#if MLINK_LOCAL_CMDS
    int16_t c = mlinkEp->localRateCmd;
    mlinkEp->localRateCmd = -2;
#else
    int16_t c = -2;
#endif
    MLINK_UNLOCK();
    return c;
}

void MLINK_IRAM MlinkCrcSet(uint8_t *pkt, uint8_t len)
{
    uint16_t c = MlinkMav::crc(pkt, len - 2, OtaCrcInitializer ^ 0x4D4C);
    pkt[len - 2] = c & 0xFF;
    pkt[len - 1] = c >> 8;
}

bool MLINK_IRAM MlinkCrcOk(const uint8_t *pkt, uint8_t len)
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

bool MlinkCrsfSend(const uint8_t *frame, uint8_t len)
{
    if (!mlinkEp)
        return false;
    MLINK_LOCK();
    const bool ok = mlinkEp->sendCrsf(frame, len);
    MLINK_UNLOCK();
    return ok;
}

uint8_t MlinkCrsfRecv(uint8_t *frame, uint8_t max)
{
    if (!mlinkEp)
        return 0;
    MLINK_LOCK();
    const uint8_t n = mlinkEp->recvCrsf(frame, max);
    MLINK_UNLOCK();
    return n;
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

// A blocking write to a port that drains slowly or not at all (USB CDC with no host blocks 100 ms per write) held
// loop() for up to ~1.6 s per 4 KB of egress. So move only what the port has room for. A port that takes nothing
// for MLINK_STUCK_MS gets the egress dropped, which is what the timed-out blocking write did: holding it would back
// up the reliable lane and the RX's CRSF (Lua) records queued on it behind the MAVLink.
#define MLINK_STUCK_MS 250
#if defined(BENCH_STATS)
static uint16_t drainFrameRem = 0;
static uint8_t drainHdr[3];
static uint8_t drainHdrPos = 0;
bool MlinkSerialInFrame() { return drainFrameRem > 0 || drainHdrPos > 0; }
#endif
void MlinkSerialDrain(Print *port, void (*tap)(const uint8_t *, uint16_t))
{
    static uint32_t lastTookMs;
    uint8_t mb[256];
    const uint32_t now = millis();
    int room = port->availableForWrite();
    if (room <= 0)
    {
        if (now - lastTookMs > MLINK_STUCK_MS)
        {
            uint16_t n;
            while ((n = MlinkSerialOut(mb, sizeof(mb))) > 0)
                if (tap)
                    tap(mb, n); // keep feeding backpack when USB CDC has no host
#if defined(BENCH_STATS)
            drainFrameRem = 0;
            drainHdrPos = 0;
#endif
        }
        return;
    }
    lastTookMs = now;
    uint16_t n;
#if defined(BENCH_STATS)
    // Emit up to one MAVLink frame boundary per call so 1 Hz #TX/#RX bench prints never splice mid-frame
    // when HardwareSerial's TX FIFO (128 B) splits a 263 B FTP frame across loop() iterations.
    while (room > 0)
    {
        uint16_t want = room < (int)sizeof(mb) ? (uint16_t)room : (uint16_t)sizeof(mb);
        if (drainFrameRem > 0)
        {
            if (want > drainFrameRem) want = drainFrameRem;
            n = MlinkSerialOut(mb, want);
            if (!n) break;
            port->write(mb, n);
            if (tap) tap(mb, n);
            room -= n;
            drainFrameRem -= n;
            if (drainFrameRem == 0) break; // clean boundary: let loop() print BENCH_STATS if due
        }
        else
        {
            const uint8_t need = (drainHdrPos == 0) ? 1 : (uint8_t)((drainHdr[0] == 0xFE ? 2 : 3) - drainHdrPos);
            if (want > need) want = need;
            n = MlinkSerialOut(mb, want);
            if (!n) break;
            port->write(mb, n);
            if (tap) tap(mb, n);
            room -= n;
            for (uint16_t i = 0; i < n; i++) drainHdr[drainHdrPos++] = mb[i];
            if (drainHdrPos == 1 && drainHdr[0] != 0xFD && drainHdr[0] != 0xFE)
            {
                drainHdrPos = 0;
            }
            else if (drainHdrPos == 2 && drainHdr[0] == 0xFE)
            {
                drainFrameRem = (uint16_t)(8 + drainHdr[1] - 2);
                drainHdrPos = 0;
            }
            else if (drainHdrPos == 3 && drainHdr[0] == 0xFD)
            {
                drainFrameRem = (uint16_t)(12 + drainHdr[1] + ((drainHdr[2] & 0x01) ? 13 : 0) - 3);
                drainHdrPos = 0;
            }
        }
    }
#else
    while (room > 0 && (n = MlinkSerialOut(mb, room < (int)sizeof(mb) ? (uint16_t)room : sizeof(mb))) > 0)
    {
        port->write(mb, n);
        if (tap)
            tap(mb, n);
        room -= n;
    }
#endif
}

// TX: while nobody answers, send short uplinks (RC + header + control): a tentative RX that is still tens of ms
// off locks on whole packets, and a long data uplink only ever reaches it cut off (CRC fail, no correction).
static volatile bool txQuiet = false;
void MLINK_IRAM MlinkTxSetQuiet(bool quiet) { txQuiet = quiet; }

uint8_t ICACHE_RAM_ATTR MlinkBuildUplink(uint8_t *pkt, const uint8_t *rcBlock, uint8_t *pktB, bool *hasB)
{
    if (hasB)
        *hasB = false;
    if (!mlinkEp)
        return 0;
    memcpy(pkt, rcBlock, 11);
#if MLINK_LOCAL_CMDS
    if (mlinkEp->localMrCmd >= 0)
    {
        mrReq = (uint8_t)mlinkEp->localMrCmd;
        mlinkEp->localMrCmd = -1;
    }
#endif
    const uint8_t mr = MlinkMrMode();
    MLINK_LOCK();
    // Suppress slot B until the session handshake has completed so B never bypasses SESS on air.
    const bool speed = mr == MLINK_MR_SPEED && pktB && !mlinkEp->sessPending();
    // plan the next frame from the backlogs (same rule as mlsim): the uplink sized to what we have, capped at half
    // the airtime when the air side is busy too; the downlink gets the rest
    // a pending control chunk (rate switch announcement) needs room too: without it an idle uplink is sized to its
    // bare header and the announcement never goes out
    // ... and so does a session chunk (an idle TX that never answered a restarted RX's session left it gated)
    const uint32_t aOnly = (mlinkEp->ctrlOutLen ? mlinkEp->ctrlOutLen + 2u : 0u) + mlinkEp->sessChunkLen() +
                           (txQuiet ? 0u : mlinkEp->streamBacklog());
    const uint32_t rel = txQuiet ? 0u : mlinkEp->relBacklog();
    uint32_t own = aOnly + rel;
    const uint32_t peer = mlinkEp->peerBacklog;
    if (speed)
    {
        const uint32_t half = (own + 1u) / 2u;
        own = half > aOnly ? half : aOnly; // A-only traffic (ctrl, sess, streams) never splits onto slot B
    }
    // per-packet CR: lengths below are in this packet's CR; grants stay in configured-CR lengths (airtime)
    pcrBeforeBuild(millis());
    const bool plain = pcrPlainNext();
    const uint16_t maxInf = txQuiet ? 0 : mlinkEp->maxInflightChunkLen();
    const bool needUpFull = maxInf > (uint16_t)(cur->upShareCap > upMinLen ? cur->upShareCap - upMinLen : 0);
    uint32_t upNext = upMinLen;
    if (peerNeedFullGrant && !needUpFull)
    {
        // Yield reliable/stream uplink body so RX gets the full idle grant to retransmit an oversized pre-step-down
        // segment (still leave room for any pending ctrl/sess chunk so a rate switch or handshake never stalls).
        const uint32_t must = (mlinkEp->ctrlOutLen ? mlinkEp->ctrlOutLen + 2u : 0u) + mlinkEp->sessChunkLen();
        upNext = upMinLen + must;
        if (upNext > cur->upCap)
            upNext = cur->upCap;
    }
    else if (own)
    {
        uint32_t want = upMinLen + own + 3 * (own / 200 + 1);
        uint32_t cap = (peer && !needUpFull) ? cur->upShareCap : cur->upCap;
        if (plain)
            cap = cur->plainFit[cap];
        upNext = want < cap ? want : cap;
        if (upNext < upMinLen)
            upNext = upMinLen;
    }
#if defined(MLINK_BENCH_PADUP)
    upNext = plain ? cur->plainFit[cur->upCap] : cur->upCap; // bench: every uplink as long as the frame allows
#endif
    uint8_t upEq = plain ? cur->liEq[upNext] : (uint8_t)upNext;
    if (upEq < upMinLen)
        upEq = upMinLen; // keep enough room for a minimum configured-CR uplink if PCR falls back next frame
    const uint8_t gNext = cur->grantFor[upEq];
    // this frame's uplink must fit the grant announced last frame
    uint16_t room = plain ? cur->plainFit[cur->upMaxFor[txCurGrant]] : cur->upMaxFor[txCurGrant];
    if (txQuiet && room > upNext)
        room = (uint16_t)upNext;
    uint16_t len = mlinkEp->buildPacket(pkt, room, millis(), gNext);
    pcrLastPlain = plain;
    txLastSync = false;
    // byte 0: the RC bits in 3..0 (MlinkRcByte0ToAir), then bit 7 plain CR, bits 6..5 multi-radio mode, bit 4 slot B
    pkt[0] = MlinkRcByte0ToAir(rcBlock[0]) | (plain ? 0x80 : 0) | (uint8_t)(mr << 5);
    if (plain)
        pcrTxPlain++;
    else
        pcrTxLi++;
    uint16_t lenB = 0;
    if (speed)
    {
        memcpy(pktB, rcBlock, 11);
        lenB = mlinkEp->buildPacket(pktB, room, millis(), gNext, 1);
        pktB[0] = MlinkRcByte0ToAir(rcBlock[0]) | (plain ? 0x80 : 0) | (uint8_t)(mr << 5) | 0x10;
        len = mrEqualize(pkt, len, pktB, lenB);
        mrTxB++;
    }
#if defined(MLINK_BENCH_PADUP)
    {
        // bench: every uplink as long as this frame allows (END chunk + zeros), so test packets are equal length
        const uint16_t padTo = room;
        if (len < padTo)
        {
            memset(pkt + len - 2, 0, padTo - len + 2);
            len = padTo;
        }
    }
#endif
    txThisGrant = txCurGrant;
    txCurGrant = gNext;
    MLINK_UNLOCK();
    MlinkCrcSet(pkt, len);
    if (speed)
    {
        MlinkCrcSet(pktB, len);
        if (hasB)
            *hasB = true;
    }
    return (uint8_t)len;
}

uint8_t ICACHE_RAM_ATTR MlinkBuildDownlink(uint8_t *pkt, const uint8_t *linkStats4, uint8_t *pktB, bool *hasB)
{
    if (hasB)
        *hasB = false;
    if (!mlinkEp)
        return 0;
    const uint8_t mr = MlinkMrMode();
    MLINK_LOCK();
    const bool speed = mr == MLINK_MR_SPEED && pktB && !mlinkEp->sessPending();
    pcrBeforeBuild(millis());
    const bool plain = pcrPlainNext();
    pcrLastPlain = plain;
    const bool needFull = mlinkEp->maxInflightChunkLen() > (uint16_t)(cur->gBusy > 11 ? cur->gBusy - 11 : 0);
#if defined(RADIO_SX128X)
    const uint8_t capBits = 0x04; // bit 2: 1625 kHz LoRa capable (SX1280)
#else
    const uint8_t capBits = 0;
#endif
    pkt[0] = PACKET_TYPE_LINKSTATS | 0x80 | (plain ? 0x40 : 0) | (needFull ? 0x08 : 0) | capBits; // bit 7 MLINK, 6 plain, 3 full-grant, 2 1625k
#if defined(BENCH_STATS)
    // bench tag, bit 5: this downlink uses the default slot (the RX missed the grant announcement)
    if (rxGrantDef)
        pkt[0] |= 0x20;
    benchDlSlot[rxGrantDef ? 1 : 0]++;
    benchDlCls[(mlinkEp->gotSinceTx() ? 2 : 0) + (rxGrantDef ? 1 : 0)]++;
#endif
    if (plain)
        pcrTxPlain++;
    else
        pcrTxLi++;
    memcpy(pkt + 1, linkStats4, 4);
    const uint8_t slot = rxGrantThis ? rxGrantThis : cur->maxLen;
    if (!mlinkEp->gotSinceTx())
        pcrSentMiss++;
    const uint16_t room = plain ? cur->plainFit[slot] : slot;
    uint16_t len = mlinkEp->buildPacket(pkt, room, millis());
    if (speed)
    {
        pktB[0] = (pkt[0] & 0xDF) | 0x10; // same flags, slot B (no bench tag)
        memcpy(pktB + 1, linkStats4, 4);
        const uint16_t lenB = mlinkEp->buildPacket(pktB, room, millis(), 0, 1);
        len = mrEqualize(pkt, len, pktB, lenB);
        mrTxB++;
    }
    MLINK_UNLOCK();
#if defined(MLINK_BENCH_PADDN)
    if (len < room)
    {
        // bench: every downlink fills its slot (END chunk + zeros), so a burst in the slot always hits payload
        memset(pkt + len - 2, 0, room - len + 2);
        len = room;
    }
#endif
    if (len == OTA8_PACKET_SIZE)
    {
        // 13 B means "standard ELRS packet" on the air; pad with an END chunk
        pkt[len - 2] = MLINK_CHUNK_END;
        if (speed)
            pktB[len - 2] = MLINK_CHUNK_END;
        len++;
    }
    MlinkCrcSet(pkt, len);
    if (speed)
    {
        MlinkCrcSet(pktB, len);
        if (hasB)
            *hasB = true;
    }
    return (uint8_t)len;
}

void ICACHE_RAM_ATTR MlinkOnPacket(const uint8_t *pkt, uint8_t len)
{
    if (!mlinkEp || len < (mlinkEp->isGround() ? 11 : 17))
        return;
    const uint32_t now = millis();
    const uint8_t slot = (pkt[0] & 0x10) ? 1 : 0; // multi-radio speed: packet B
    if (slot)
        mrRxB++;
    if (!mlinkEp->isGround())
    {
        const uint8_t m = (pkt[0] >> 5) & 3; // the TX's effective multi-radio mode
        if (m <= MLINK_MR_SPEED)
            mrReq = m;
    }
    // plain-CR flag: uplink byte 0 bit 7, downlink byte 0 bit 6
    pcrRxBytes += len;
#if defined(BENCH_STATS)
    if (mlinkEp->isGround() && !slot)
        benchDlSlot[(pkt[0] & 0x20) ? 3 : 2]++; // TX: downlinks received by slot kind
    if (mlinkEp->isGround() && !slot)
        benchDlCls[4 + ((pkt[mlinkEp->peerExtHdr] & 0x80) ? 2 : 0) + ((pkt[0] & 0x20) ? 1 : 0)]++;
#endif
    if (pkt[0] & (mlinkEp->isGround() ? 0x40 : 0x80))
        pcrRxPlain++;
    else
        pcrRxLi++;
    MLINK_LOCK();
    mlinkEp->onPacket(pkt, len, now, slot);
    if (!slot)
    {
        if (mlinkEp->isGround())
        {
            peerNeedFullGrant = (pkt[0] & 0x08) != 0;
            peerCap1625 = (pkt[0] & 0x04) != 0;
        }
        // a downlink after our SYNC (or after an uplink LBT kept off the air): its ack bit is not about our last
        // MLINK packet, which the previous downlink already answered. Counting it again was a phantom loss.
        if (!(mlinkEp->isGround() && txLastSync))
            pcrFeedback(mlinkEp->peerGotLast, now);
        pcrAwait = false;
        pcrHeard = true;
    }
    if (!mlinkEp->isGround())
    {
        rxAnnGrant = mlinkEp->lastGrant; // the grant for the next frame
        rxAnnValid = true;
        if (mlinkEp->ctrlInNew)
        {
            mlinkEp->ctrlInNew = false;
            MlinkRateTab *t = mlinkEp->ctrlInLen >= 3 && mlinkEp->ctrlIn[0] == 'R' ? findTabByEnum(mlinkEp->ctrlIn[1]) : nullptr;
            if (t)
            {
                if (swRate < 0)
                {
                    swNonce = mlinkEp->ctrlIn[2];
                    swRate = t->rateIdx;
                    swSched++;
                    const uint16_t tgtSeg = segMaxForTab(t);
                    if (tgtSeg && (!mlinkEp->pol.segMax || tgtSeg < mlinkEp->pol.segMax))
                        mlinkEp->pol.segMax = tgtSeg;
                }
                else if (swRate != t->rateIdx || swNonce != mlinkEp->ctrlIn[2])
                    swIgnored++;
            }
        }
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
