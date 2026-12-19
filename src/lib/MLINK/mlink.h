#pragma once
// MLINK: MAVLink-aware link layer for a dedicated ELRS MAVLink mode (5.x prototype).
//
// Data plane, per direction:
//  - MAVLink frames are parsed on ingress and re-encoded as compact "records"
//      [code 1B (msg table index; 0xFF = escape + 3B msgid, 0xFE = raw frame + 2B len, 0xFD = CRSF frame + 1B len)]
//      [pair 1B (static sys/comp table; 0xFF = escape + 2B)] [len 1B] [payload]
//    The far end rebuilds MAVLink v2 with its own seq and a fresh CRC (CRC_EXTRA from the table).
//  - Reliable class (params, missions, commands, FTP, STATUSTEXT, ...): ordered byte stream of records,
//    segmented, selective-repeat ARQ with a 16-segment window, cumulative ack + 16-bit SACK bitmap.
//  - Stream class (telemetry): latest-wins table keyed by sys/comp/msgid/instance; a newer copy replaces
//    a queued older one, so a slow link lowers update rates instead of corrupting frames.
//
// Air interface: fixed frame period, ground (TX) is master. Each frame = one uplink packet then one downlink
// packet. The uplink carries the downlink grant for the same frame, so the split adapts every frame with no
// agreement state to lose (the air side only ever transmits in response to an uplink it decoded).
#include <cstdint>
#include <cstring>
#include <cstdlib>

#ifndef MLINK_WINDOW
#define MLINK_WINDOW 16 // segments in flight per direction
#endif
#define MLINK_SEQ_MOD 64
#define MLINK_MAX_PKT 255
#define MLINK_STREAM_SLOTS 64 // wire limit (6-bit slot); actual counts below, by direction
#ifndef MLINK_SLOTS_AIR
#define MLINK_SLOTS_AIR 40 // streams the air side sends (FC telemetry: ArduPilot uses ~30 keys)
#endif
#ifndef MLINK_SLOTS_GND
#define MLINK_SLOTS_GND 12 // streams the ground side sends (GCS heartbeat, RC override, forwarded ADS-B, ...)
#endif
#ifndef MLINK_SEG_MAX
#define MLINK_SEG_MAX 120  // largest ARQ segment payload (air packets are <= 128 B)
#endif
#define MLINK_STREAM_REC_MAX 96 // longer telemetry records go on the reliable lane
#define MLINK_REL_TX_BUF 4096     // priority lane: commands, missions, STATUSTEXT
// the GCS-side local commands (COMMAND_LONG 31010..31014 to component 68): rate pin, injected loss, burst source,
// multi-radio mode, virtual path loss. Bench builds and the host tests only; a release build forwards them to the FC.
#if !defined(ARDUINO) || defined(BENCH_STATS)
#define MLINK_LOCAL_CMDS 1
#else
#define MLINK_LOCAL_CMDS 0
#endif

#ifndef MLINK_FLOW_HEADROOM
#define MLINK_FLOW_HEADROOM 24576 // bulk-lane bytes kept free above the flow-gate close point (~0.5 s at 460800)
#endif
#ifndef MLINK_REL_TX_BUF_LO
#define MLINK_REL_TX_BUF_LO 61440 // bulk lane (air): a whole ArduPilot param list (~40 KB compact) with room to spare
#endif
#ifndef MLINK_REL_TX_BUF_LO_GND
#define MLINK_REL_TX_BUF_LO_GND 16384 // bulk lane (ground/TX): mission & FTP writes are stop-and-wait (~60 frames headroom)
#endif
#define MLINK_REL_RX_BUF 2048
#define MLINK_EGRESS_BUF 4096
#define MLINK_REC_CRSF 0xFD  // record: [0xFD][len][CRSF frame], ELRS's own CRSF (RX Lua, device info, MSP) on the reliable lane
#define MLINK_CRSF_IN_BUF 512

// chunk kinds inside a packet body
#define MLINK_CHUNK_END 0x00
#define MLINK_CHUNK_SEG 0x40    // | seq(6), then len(1), data
#define MLINK_CHUNK_STREAM 0x80 // then one record
#define MLINK_CHUNK_SEG_LO 0xC0 // | seq(6): segment carrying bulk-lane bytes
#define MLINK_CHUNK_CTRL 0x01   // then len(1), payload: link control for the glue (e.g. rate switch), first in a packet
#define MLINK_CHUNK_SESS 0x02   // then mySession(1), echo of the peer's session(1): see MlinkEndpoint::setSession
#define MLINK_CHUNK_SESS_ECHO 0x03 // same, from an end whose own session is already echoed: answers need no answer

struct MlinkStats
{
    uint32_t pktTx, pktRx;              // packets built / accepted
    uint32_t relBytesIn, relBytesOut;   // reliable record bytes queued / delivered in order
    uint32_t segSent, segRetx, segDupRx;
    uint32_t strIn, strSent, strSuperseded, strEvicted;
    uint32_t framesIn, framesOut, framesBad, rawFrames;
    uint32_t relDropFull;               // reliable records refused (ingress buffer full)
    uint16_t strSlotsHi, strRecHi;      // most stream slots ever in use at once; longest stream record
    uint64_t strAgeSumMs;               // sum of queue age of sent stream records
    uint32_t strDelta, strFull, deltaMiss, strBytes, strRawBytes, deltaResets, segDupSent;
    uint32_t relFlush, sessGatedPkts; // reliable lane flushed (undecodable head record); packets held by the session gate
    uint32_t dbgMissInfo; uint32_t dbgAckBits, dbgFullRx, dbgDeltaRx; // last miss: slot<<24|ver<<20|back<<16|ring vers (4x4 bits, 0xF=empty)
    uint8_t dbgTxCum, dbgRxCum, dbgNextSeq; uint16_t dbgRxBm;  // last ack sent / received, sender next seq // delta coding: chunks, misses, bytes on air vs full
};

// ---------------- MAVLink ingress parser / egress builder ----------------
class MlinkMav
{
public:
    // feed serial bytes; complete frames are handed to onFrame(frame, len)
    template <typename F> void parse(const uint8_t *d, uint32_t n, F onFrame)
    {
        for (uint32_t i = 0; i < n; i++)
        {
            uint8_t c = d[i];
            if (pos == 0)
            {
                if (c != 0xFD && c != 0xFE)
                    continue;
                need = 0;
            }
            buf[pos++] = c;
            if (pos == 2)
                need = (buf[0] == 0xFD) ? (uint16_t)(12 + buf[1]) : (uint16_t)(8 + buf[1]);
            if (pos == 3 && buf[0] == 0xFD && (buf[2] & 0x01))
                need += 13; // signed
            if (need && pos >= need)
            {
                onFrame(buf, pos);
                pos = 0;
            }
            if (pos >= sizeof(buf))
                pos = 0;
        }
    }
    static bool checkCrc(const uint8_t *f, uint16_t len, uint8_t crcExtra);
    static uint16_t crc(const uint8_t *d, uint16_t n, uint16_t c = 0xFFFF);

private:
    uint8_t buf[300];
    uint16_t pos = 0, need = 0;
};

// encode a MAVLink frame into a record; returns record length, 0 = drop (bad), sets reliable/key
uint16_t mlinkEncodeRecord(const uint8_t *frame, uint16_t len, uint8_t *rec, uint8_t &reliable, uint32_t &key, MlinkStats &st);
// decode one record from rec (avail bytes); returns consumed bytes or 0 if incomplete; emits a frame via out
class MlinkEgress
{
public:
    // returns consumed, 0 if more bytes needed
    uint16_t decode(const uint8_t *rec, uint16_t avail, uint8_t *frameOut, uint16_t &frameLen);

private:
    uint8_t seqFor(uint8_t sys, uint8_t comp);
    uint16_t seqKey[16];
    uint8_t seqVal[16];
    uint8_t seqN = 0;
};
uint16_t mlinkRecordLen(const uint8_t *rec, uint16_t avail); // 0 if incomplete

// ---------------- byte ring ----------------
// ring over a buffer allocated at run time (the bulk lane: as big as the heap allows, see MlinkRelTx::allocBulk)
class MlinkDynRing
{
public:
    void init(uint8_t *mem, uint16_t capacity) { buf = mem; N = mem ? capacity : 0; head = count = 0; }
    uint8_t *release() { uint8_t *p = buf; buf = nullptr; N = head = count = 0; return p; }
    uint16_t capacity() const { return N; }
    uint16_t size() const { return count; }
    uint16_t free() const { return N - count; }
    bool push(const uint8_t *d, uint16_t n)
    {
        if (n > free())
            return false;
        for (uint16_t i = 0; i < n; i++)
            buf[((uint32_t)head + count + i) % N] = d[i];
        count += n;
        return true;
    }
    uint16_t peek(uint8_t *d, uint16_t n, uint16_t off = 0) const
    {
        if (off >= count)
            return 0;
        if (n > count - off)
            n = count - off;
        for (uint16_t i = 0; i < n; i++)
            d[i] = buf[((uint32_t)head + off + i) % N];
        return n;
    }
    void drop(uint16_t n)
    {
        if (n > count)
            n = count;
        if (N)
            head = (uint16_t)(((uint32_t)head + n) % N);
        count -= n;
    }

private:
    uint8_t *buf = nullptr;
    uint16_t N = 0, head = 0, count = 0;
};

template <uint16_t N> class MlinkRing
{
public:
    uint16_t size() const { return count; }
    uint16_t free() const { return N - count; }
    bool push(const uint8_t *d, uint16_t n)
    {
        if (n > free())
            return false;
        for (uint16_t i = 0; i < n; i++)
            buf[(head + count + i) % N] = d[i];
        count += n;
        return true;
    }
    uint16_t peek(uint8_t *d, uint16_t n, uint16_t off = 0) const
    {
        if (off >= count)
            return 0;
        if (n > count - off)
            n = count - off;
        for (uint16_t i = 0; i < n; i++)
            d[i] = buf[(head + off + i) % N];
        return n;
    }
    void drop(uint16_t n)
    {
        if (n > count)
            n = count;
        head = (head + n) % N;
        count -= n;
    }

private:
    uint8_t buf[N];
    uint16_t head = 0, count = 0;
};

// ---------------- reliable sender (selective repeat) ----------------
class MlinkRelTx
{
public:
    static_assert(MLINK_WINDOW <= 16, "SACK bitmap bit 15 is reserved for the cum-held flag");
    MlinkRelTx() = default;
    MlinkRelTx(const MlinkRelTx &) = delete;
    MlinkRelTx &operator=(const MlinkRelTx &) = delete;
    ~MlinkRelTx() { free(qLo.release()); }
    bool push(const uint8_t *rec, uint16_t n, bool bulk) { return bulk ? qLo.push(rec, n) : q.push(rec, n); }
    // allocate the bulk lane up to maxBytes: returns the size obtained
    uint16_t allocBulk(uint16_t maxBytes = MLINK_REL_TX_BUF_LO);
    uint16_t bulkCapacity() const { return qLo.capacity(); }
    uint32_t backlog() const; // unsent + unacked bytes
    uint32_t bulkBacklog() const { return qLo.size(); }
    // write segment chunks into out (max bytes), returns bytes written; pktStamp = stamp of this packet
    uint16_t fill(uint8_t *out, uint16_t max, uint32_t pktStamp, MlinkStats &st, bool retxOnly = false);
    // copies of in-flight (unacked) segments not already in this packet, newest first, into spare room: covers a lost
    // ack without waiting a frame. Costs no airtime beyond spare room and no RAM (the copies live in the window).
    uint16_t fillDup(uint8_t *out, uint16_t max, uint32_t pktStamp, MlinkStats &st);
    bool hasRetx() const;
    uint16_t maxInflightChunkLen() const; // largest (2 + s.len) among currently unacked segments, or 0
    uint8_t nextSeqNo() const { return nextSeq; }
    // ack from peer, covering our packets with stamp <= coveredStamp
    void onAck(uint8_t cum, uint16_t bitmap, uint32_t coveredStamp);
    void reset(); // drop everything (queued, in flight), restart at seq 0
    uint16_t maxSeg = MLINK_SEG_MAX;

private:
    struct Seg { bool used, retx, bulk; uint8_t seq; uint8_t len; uint32_t stamp; uint8_t data[MLINK_SEG_MAX]; };
    Seg win[MLINK_WINDOW];
    uint8_t nextSeq = 0;
    MlinkRing<MLINK_REL_TX_BUF> q;
    MlinkDynRing qLo;
    uint16_t inflightBytes = 0;
};

// ---------------- reliable receiver ----------------
class MlinkRelRx
{
public:
    // returns false if the segment could not be accepted (no space)
    void onSegment(uint8_t seq, bool bulk, const uint8_t *d, uint8_t len, MlinkStats &st);
    void ack(uint8_t &cum, uint16_t &bitmap) const;
    void reset();
    // move held in-order segments into the output rings (call after the consumer frees space)
    void drain(MlinkStats &st);
    uint8_t nextExpected() const { return next; }
    MlinkRing<MLINK_REL_RX_BUF> out;   // in-order record bytes, priority lane
    MlinkRing<MLINK_REL_RX_BUF> outLo; // bulk lane

private:
    struct Slot { bool have, bulk; uint8_t len; uint8_t data[MLINK_SEG_MAX]; };
    Slot ro[MLINK_WINDOW];
    uint8_t next = 0;
};

// ---------------- latest-wins stream table, with delta coding ----------------
// STREAM chunk: [0x80 | slot(6)] [V = isDelta<<7 | back(3)<<4 | ver(4)] then
//   full : the record (code, pair, len, payload)
//   delta: [dlen] [plen] [zrle(payload XOR base)]  where base = version (ver - back) of this slot, which the receiver
//          confirmed (packet-level "got your last" bit) and still holds (receiver keeps MLINK_DELTA_VERS versions per slot)
#define MLINK_DELTA_MAXPL 64
#define MLINK_DELTA_VERS 4
uint16_t mlinkRecordHdrLen(const uint8_t *rec);

class MlinkStreams
{
public:
    void put(uint32_t key, const uint8_t *rec, uint16_t len, uint32_t nowMs, MlinkStats &st);
    // write oldest pending records as STREAM chunks into out, returns bytes written
    uint16_t fill(uint8_t *out, uint16_t max, uint32_t nowMs, MlinkStats &st);
    // the peer did (or did not) receive the packet we last sent
    void onLastPacketAck(bool got);
    // the peer could not decode a delta (lost base, e.g. after a reboot): forget every base, send full copies again
    void resetBases();
    uint16_t pendingBytes() const;
    bool deltaEnabled = true;
    bool prioEnabled = true; // weight queue time by message importance (HUD-critical first when the link is short)

private:
    struct Ent
    {
        bool used, pending, sentFlag;
        uint32_t key;
        uint32_t t;             // when the newest copy arrived (age statistic)
        uint32_t since;         // when this slot became pending (scheduling: a superseded copy keeps its place)
        uint8_t prio;           // importance weight (1..4) from the message id
        uint8_t len;
        uint8_t rec[MLINK_STREAM_REC_MAX];
        uint8_t ver;            // version of the last copy put on the air
        int8_t baseVer;         // newest version the receiver confirmed, -1 = none
        uint8_t baseLen, sentVer, sentLen;
        uint8_t base[MLINK_DELTA_MAXPL], sent[MLINK_DELTA_MAXPL];
    };
    uint16_t encode(Ent &x, uint8_t slot, uint8_t *out, uint16_t room, MlinkStats &st, bool commit);
    struct Span
    {
        Ent *p = nullptr;
        uint8_t n = 0;
        Ent *begin() const { return p; }
        Ent *end() const { return p + n; }
        Ent &operator[](int i) const { return p[i]; }
    } e;

public:
    // allocate n slots (heap); false if out of memory (then nothing is ever sent as a stream)
    bool init(uint8_t n)
    {
        e.p = (Ent *)calloc(n, sizeof(Ent));
        e.n = e.p ? n : 0;
        return e.p != nullptr;
    }
    MlinkStreams() = default;
    MlinkStreams(const MlinkStreams &) = delete;
    MlinkStreams &operator=(const MlinkStreams &) = delete;
    ~MlinkStreams() { free(e.p); }
};

class MlinkStreamRx
{
public:
    // parse one STREAM chunk at c (avail bytes), emit the rebuilt record into recOut; returns consumed bytes
    // (0 = malformed), recLen = 0 if nothing to deliver (missing base)
    uint16_t onChunk(const uint8_t *c, uint16_t avail, uint8_t *recOut, uint16_t &recLen, MlinkStats &st);

private:
    struct Ver { bool valid; uint8_t ver, hl, len; uint8_t hdr[8]; uint8_t data[MLINK_DELTA_MAXPL]; };
    struct Ring { Ver v[MLINK_DELTA_VERS]; uint8_t nextIns; };
    Ring *r = nullptr;
    uint8_t nSlots = 0;

public:
    void reset()
    {
        if (r)
            memset(r, 0, nSlots * sizeof(Ring));
    }
    bool init(uint8_t n)
    {
        r = (Ring *)calloc(n, sizeof(Ring));
        nSlots = r ? n : 0;
        return r != nullptr;
    }
    MlinkStreamRx() = default;
    MlinkStreamRx(const MlinkStreamRx &) = delete;
    MlinkStreamRx &operator=(const MlinkStreamRx &) = delete;
    ~MlinkStreamRx() { free(r); }
};

// ---------------- endpoint ----------------
struct MlinkPolicy
{
    uint8_t relSharePct = 60; // when both classes are waiting, reliable gets at most this share of a packet
    // Largest packet body (bytes after the MLINK header, before CRC) the link glue can ALWAYS give this end while it
    // has reliable data in flight. New segments are cut to fit it, so any segment can be retransmitted in any later
    // packet. 0 = no limit (fixed-size packets).
    uint16_t segMax = 0;
    bool retxFirst = true;  // retransmissions get the whole body before anything else
    bool dupSpare = false;  // fill spare room with copies of unacked segments (fillDup)
    // Air side -> FC flow gate (ArduPilot RADIO_STATUS semantics, GCS_Common.cpp handle_radio_status): params/FTP
    // only flow while the last txbuf > 33; each report <50 adds 20-60 ms to every stream interval, 91-95 removes 20.
    // Gate closes above flowHi bulk bytes and reopens below flowLo; while closed report 30 once a second, then
    // report 93 at 10 Hz until the slowdown we caused is unwound, else 100 once a second.
    bool flowGate = true;
    uint32_t flowHi = 45056, flowLo = 30720; // only near full: gating makes ArduPilot slow its streams x4
    bool drainHeld = true;  // re-drain held in-order segments after the consumer frees ring space
};

class MlinkEndpoint
{
public:
    explicit MlinkEndpoint(bool isGround) : extHdr(isGround ? 11 : 5), peerExtHdr(isGround ? 5 : 11), ground(isGround)
    {
        // stream tables by direction: we send our side's streams and receive the peer's
        streams.init(isGround ? MLINK_SLOTS_GND : MLINK_SLOTS_AIR);
        streamRx.init(isGround ? MLINK_SLOTS_AIR : MLINK_SLOTS_GND);
        // flow gate thresholds follow what the heap gave us. The FC keeps sending for a while after the gate closes
        // (its UART tx buffer plus its reaction time; SITL measured 10-15 KB at 460800), so keep MLINK_FLOW_HEADROOM
        // free above the close point; reopen two thirds of the way down. Small lanes fall back to 3/4 and 1/2.
        const uint32_t cap = relTx.allocBulk(isGround ? MLINK_REL_TX_BUF_LO_GND : MLINK_REL_TX_BUF_LO);
        pol.flowHi = cap >= 2 * MLINK_FLOW_HEADROOM ? cap - MLINK_FLOW_HEADROOM : cap * 3 / 4;
        pol.flowLo = cap >= 2 * MLINK_FLOW_HEADROOM ? pol.flowHi * 2 / 3 : cap / 2;
    }
    // serial side
    void ingress(const uint8_t *d, uint32_t n, uint32_t nowMs);
    uint16_t egressAvail() const { return egress.size(); }
    uint16_t egressRead(uint8_t *d, uint16_t n)
    {
        uint16_t r = egress.peek(d, n);
        egress.drop(r);
        if (r && pol.drainHeld)
            deliverRel();
        return r;
    }
    // air side. Packet = [extHdr bytes owned by the caller (RC / link stats)] [MLINK header 4 B] [chunks] [CRC16 2 B, caller].
    // Air interface must strictly alternate (TDD): an ack in a received packet covers everything this end sent before it.
    // slot: multi-radio "speed" mode sends two packets per frame, A (slot 0, primary frequency) and B (slot 1, second
    // frequency). B carries reliable data and acks only: streams, control chunks and the packet-level ack bits (the
    // "got your last" delta-base confirmation, the delta reset request) live in A, so a lost B can never confirm a
    // delta base the peer does not have. Build A before B; the peer's ack covers both.
    uint16_t buildPacket(uint8_t *pkt, uint16_t maxLen, uint32_t nowMs, uint8_t grantOut = 0, uint8_t slot = 0);
    void onPacket(const uint8_t *pkt, uint16_t len, uint32_t nowMs, uint8_t slot = 0);
    uint32_t backlogBytes() const { return relTx.backlog() + streams.pendingBytes(); }
    uint32_t relBacklog() const { return relTx.backlog(); }
    uint16_t maxInflightChunkLen() const { return relTx.maxInflightChunkLen(); }
    uint16_t streamBacklog() const { return streams.pendingBytes(); }
    uint32_t peerBacklog = 0; // from the last downlink header (ground only)
    uint8_t lastGrant = 0;    // grant from the last uplink (air only)
    bool peerGotLast = false; // the last received packet said the peer got our previous one
    uint8_t extHdr;           // caller-owned leading bytes of OUR packets: ground 11 (OTA8 RC block), air 5 (type + OTA_LinkStats)
    uint8_t peerExtHdr;       // ... and of the packets we receive
    uint16_t headerLen() const { return (uint16_t)(extHdr + 4); }
    bool isGround() const { return ground; }
    bool gotSinceTx() const { return rxSinceTx; } // the next packet will say "got your last"
    MlinkPolicy pol;
    MlinkStats st{};
    void setDelta(bool on) { streams.deltaEnabled = on; }
    void setPrio(bool on) { streams.prioEnabled = on; }
    // air side: call often (every packet is fine); may queue a RADIO_STATUS toward the FC
    void flowTick(uint32_t nowMs);
    uint8_t flowRssi = 255, flowRemRssi = 255; // filled by the glue if it has them (255 = unknown)
    // link control riding in packets: set ctrlOut/ctrlOutLen to send it in every packet until cleared; a received one
    // lands in ctrlIn/ctrlInLen with ctrlInNew set (the glue clears the flag)
    uint8_t ctrlOut[6], ctrlOutLen = 0;
#if MLINK_LOCAL_CMDS
    // local command for this radio (not forwarded): COMMAND_LONG to component 68 (MAV_COMP_ID_TELEMETRY_RADIO) with
    // command 31010 (MAV_CMD_USER_1): param1 = MLINK rate index to pin, or -1 = automatic. -2 = none pending.
    volatile int16_t localRateCmd = -2;
    // bench: command 31011 param1 = injected loss % (both directions, applied by the TX glue); -1 = none pending
    volatile int8_t localLossCmd = -1;
    // command 31013 param1 = multi-radio mode for MLINK: 0 off, 1 redundancy, 2 speed; -1 = none pending
    volatile int8_t localMrCmd = -1;
    // bench: command 31014 param1 = virtual path loss dB taken off the RSSI/SNR the TX's auto-rate and dynamic power
    // see, param2 = dynamic power 0/1, param3 = power level 0..7 (-1 = keep); localPathCmd -1 = none pending
    volatile int16_t localPathCmd = -1;
    volatile int8_t localDynCmd = -1, localPwrCmd = -1;
    volatile int8_t localDnOffCmd = 0; // param4: dB the downlink loses less than the uplink (an RX running more power)
    // bench: command 31012 param1 = co-located burst length us, param2 = % of uplinks; -1 = none pending
    volatile int32_t localBurstUs = -1;
    volatile int8_t localBurstPct = -1;
#endif
    uint8_t ctrlIn[6], ctrlInLen = 0;
    volatile bool ctrlInNew = false;
    // Session: a random nonzero byte per boot. Each end announces it (with an echo of the peer's) until the peer
    // echoes it back. A peer whose session changes has restarted: its reliable lane starts again at seq 0 and it
    // holds no stream bases, so ours are reset to match (without this, a TX reboot with the RX still up left the
    // reliable lane dead: every new segment looked like an old duplicate). 0 = never set (host tools): no announcing.
    void setSession(uint8_t s) { mySess = s; sessAcked = (s == 0); sessSent = false; }
    uint32_t sessResets = 0;
    // CRSF frames for the radios themselves (RX parameters, device info, MSP commands): queued on the reliable
    // lane's priority side; received ones wait in crsfIn as [len][frame] until the glue takes them
    bool sendCrsf(const uint8_t *frame, uint8_t len);
    uint8_t recvCrsf(uint8_t *out, uint8_t max);
    uint8_t sessMine() const { return mySess; }
    // bytes the next packet's session chunk needs (the uplink is sized to its backlog: an idle TX must still answer)
    uint8_t sessChunkLen() const { return (mySess && (!sessAcked || sessReply)) ? 3 : 0; }
    uint8_t sessPeer() const { return peerSess; }
    bool sessIsAcked() const { return sessAcked; }
    bool sessPending() const { return mySess && (!sessAcked || !peerSess); }
    uint8_t lastTxbuf = 100;

private:
    void deliverRel();
    void deliverLane(MlinkRing<MLINK_REL_RX_BUF> &ring);
    bool ground;
    uint32_t txStamp = 0;
    MlinkMav mav;
    MlinkRelTx relTx;
    MlinkRelRx relRx;
    MlinkStreams streams;
    MlinkStreamRx streamRx;
    bool rxSinceTx = false;
    uint8_t mySess = 0, peerSess = 0, sessReply = 0;
    bool sessAcked = true;
    bool sessSent = false;   // true once we have transmitted at least one SESS chunk for mySess
    bool peerKnewUs = false; // the peer echoed our session at least once (an echo of 0 after that = it restarted)
    // sessions in use but the peer's still unknown: its segments and acks may belong to a session that is gone
    bool sessGated() const { return mySess && !peerSess; }
    void onPeerSession(uint8_t s, uint8_t echo, bool peerAcked);
    uint32_t lastMissSeen = 0;
    bool deltaResetReq = false; // we missed a delta: ask the peer to resend full copies (bit 6 of the ack byte)
    bool flowClosed = false;
    uint16_t flowSlowMs = 0;   // our estimate of the FC's stream_slowdown_ms that our reports caused
    uint32_t flowNext = 0;
    uint8_t flowSeq = 0;
    uint32_t shareRel = 0, shareStr = 0; // decayed bytes sent per class (x16), for the long-run reliable/stream split
    // scratch for the receive path (runs in the radio ISR on ESP32: keep it off the small ISR stack; calls are serialised)
    uint8_t scrA[300], scrB[300];
    MlinkEgress eg;
    MlinkRing<MLINK_EGRESS_BUF> egress;
    MlinkRing<MLINK_CRSF_IN_BUF> crsfIn;
};

uint8_t mlinkBacklogEncode(uint32_t bytes);
uint32_t mlinkBacklogDecode(uint8_t code);
