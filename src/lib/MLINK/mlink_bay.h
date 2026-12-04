#pragma once
// Single-wire CRSF bay MAVLink tunnel (CRSF extended frame 0xAA).
// Pure codec, window budget math, sequence-gap and credit tracking; zero Arduino deps for native testing.
#include <cstdint>
#include <cstring>

static constexpr uint8_t BAY_MAV_FRAME_TYPE = 0xAA;
static constexpr uint8_t BAY_MAV_KIND_DATA = 0;
static constexpr uint8_t BAY_MAV_KIND_HEARTBEAT = 1;
static constexpr uint8_t BAY_MAV_FLAG_DATA_WAITING = 0x01;

static constexpr uint8_t BAY_MAV_MAX_BODY = 56;        // 64 B CRSF max - 8 B overhead
static constexpr uint8_t BAY_MAV_HDR_OVERHEAD = 8;     // sync(1)+len(1)+type(1)+dest(1)+orig(1)+kind(1)+seq(1)+crc(1)
static constexpr uint8_t BAY_MAV_HB_BODY_LEN = 3;      // u16 credit LE + u8 flags
static constexpr uint8_t BAY_MAV_HB_WIRE_LEN = BAY_MAV_HDR_OVERHEAD + BAY_MAV_HB_BODY_LEN; // 11 B

static constexpr uint32_t BAY_MAV_HB_INTERVAL_MS = 250;
static constexpr uint32_t BAY_MAV_LIVENESS_MS = 1000;
static constexpr uint32_t BAY_MAV_MAX_BUDGET = 400;
static constexpr uint32_t BAY_MAV_TURNAROUND_BYTES = 12;
static constexpr uint8_t BAY_MAV_UPLINK_MAX_FRAMES = 4;

// CRC-8 DVB-S2 (poly 0xD5), matching CRSF.
static inline uint8_t bayMavCrc8D5(const uint8_t *data, uint8_t len)
{
    uint8_t c = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        c ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0xD5) : (uint8_t)(c << 1);
    }
    return c;
}

// Downlink/uplink byte budget for one half-duplex window using the existing 87% wire-time rule
// without the legacy 128 B clamp. Uses 64-bit math to avoid overflow at 1.87 Mbaud * 150 ms.
static inline uint32_t bayMavWindowBudget(uint32_t baud, uint32_t intervalUs, uint32_t usedBytes,
                                          uint32_t maxBudget = BAY_MAV_MAX_BUDGET)
{
    const uint64_t winBytes = ((uint64_t)baud * (uint64_t)intervalUs * 87ULL) / 1000000000ULL;
    const uint64_t overhead = (uint64_t)usedBytes + BAY_MAV_TURNAROUND_BYTES;
    if (winBytes <= overhead)
        return 0;
    const uint64_t rem = winBytes - overhead;
    return rem > maxBudget ? maxBudget : (uint32_t)rem;
}

// Build a complete 0xAA CRSF extended frame into `out` (must hold >= 8 + bodyLen bytes).
// Returns total wire length (8 + bodyLen), or 0 on invalid arguments.
static inline uint8_t bayMavBuildFrame(uint8_t *out, uint8_t dest, uint8_t orig,
                                       uint8_t kind, uint8_t seq,
                                       const uint8_t *body, uint8_t bodyLen)
{
    if (bodyLen > BAY_MAV_MAX_BODY)
        return 0;
    out[0] = 0xC8; // CRSF_SYNC_BYTE
    out[1] = (uint8_t)(6 + bodyLen); // type(1)+dest(1)+orig(1)+kind(1)+seq(1)+body+crc(1)
    out[2] = BAY_MAV_FRAME_TYPE;
    out[3] = dest;
    out[4] = orig;
    out[5] = kind;
    out[6] = seq;
    if (bodyLen && body)
        memcpy(out + 7, body, bodyLen);
    out[7 + bodyLen] = bayMavCrc8D5(out + 2, (uint8_t)(5 + bodyLen));
    return (uint8_t)(BAY_MAV_HDR_OVERHEAD + bodyLen);
}

static inline uint8_t bayMavBuildHeartbeat(uint8_t *out, uint8_t dest, uint8_t orig,
                                           uint8_t seq, uint16_t credit, uint8_t flags)
{
    uint8_t body[BAY_MAV_HB_BODY_LEN] = {
        (uint8_t)(credit & 0xFF),
        (uint8_t)(credit >> 8),
        flags,
    };
    return bayMavBuildFrame(out, dest, orig, BAY_MAV_KIND_HEARTBEAT, seq, body, sizeof(body));
}

struct BayMavParsed
{
    uint8_t dest;
    uint8_t orig;
    uint8_t kind;
    uint8_t seq;
    const uint8_t *body;
    uint8_t bodyLen;
    uint16_t credit; // valid when kind == BAY_MAV_KIND_HEARTBEAT
    uint8_t flags;   // valid when kind == BAY_MAV_KIND_HEARTBEAT
};

// Parse and validate a 0xAA frame (either already CRC-checked by caller or with verifyCrc=true).
static inline bool bayMavParseFrame(const uint8_t *frame, uint8_t wireLen,
                                    uint8_t expectDest, uint8_t expectOrig,
                                    BayMavParsed &out, bool verifyCrc = false)
{
    if (wireLen < BAY_MAV_HDR_OVERHEAD || wireLen > 64)
        return false;
    if (frame[1] + 2 != wireLen)
        return false;
    if (frame[2] != BAY_MAV_FRAME_TYPE)
        return false;
    if (frame[3] != expectDest || frame[4] != expectOrig)
        return false;
    if (verifyCrc && bayMavCrc8D5(frame + 2, (uint8_t)(wireLen - 3)) != frame[wireLen - 1])
        return false;

    const uint8_t bodyLen = (uint8_t)(wireLen - BAY_MAV_HDR_OVERHEAD);
    out.dest = frame[3];
    out.orig = frame[4];
    out.kind = frame[5];
    out.seq = frame[6];
    out.body = frame + 7;
    out.bodyLen = bodyLen;
    out.credit = 0;
    out.flags = 0;

    if (out.kind == BAY_MAV_KIND_HEARTBEAT)
    {
        if (bodyLen < BAY_MAV_HB_BODY_LEN)
            return false;
        out.credit = (uint16_t)out.body[0] | ((uint16_t)out.body[1] << 8);
        out.flags = out.body[2];
        return true;
    }
    if (out.kind == BAY_MAV_KIND_DATA)
    {
        return bodyLen > 0 && bodyLen <= BAY_MAV_MAX_BODY;
    }
    return false;
}

// Per-direction DATA sequence tracker: first DATA frame after boot/timeout syncs without a gap.
struct BayMavSeqRx
{
    bool synced = false;
    uint8_t expected = 0;
    uint32_t gaps = 0;

    void reset() { synced = false; }

    // Returns true if a sequence gap was detected (caller should drop partial MAVLink frame).
    bool onData(uint8_t seq)
    {
        bool gap = false;
        if (synced && seq != expected)
        {
            gaps++;
            gap = true;
        }
        synced = true;
        expected = (uint8_t)(seq + 1);
        return gap;
    }
};

// Uplink credit tracker (sender side): updated on peer HEARTBEAT, decremented as DATA is sent.
struct BayMavCreditTx
{
    uint16_t credit = 0;
    uint32_t stalls = 0;

    void reset() { credit = 0; }
    void onHeartbeat(uint16_t peerCredit) { credit = peerCredit; }
    uint16_t allowed(uint16_t want) const { return want < credit ? want : credit; }
    void onSent(uint16_t sent) { credit = sent >= credit ? 0 : (uint16_t)(credit - sent); }
};
