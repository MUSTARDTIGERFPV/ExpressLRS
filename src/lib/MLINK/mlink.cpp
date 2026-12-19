#include "mlink.h"
#include <cstdlib>
#if defined(PLATFORM_ESP32)
#include <esp_attr.h>
#endif
#ifndef MLINK_DRAM_ATTR
#if defined(DRAM_ATTR)
#define MLINK_DRAM_ATTR DRAM_ATTR
#else
#define MLINK_DRAM_ATTR
#endif
#endif
#ifndef MLINK_IRAM_ATTR
#if defined(PLATFORM_ESP32) && defined(IRAM_ATTR)
#define MLINK_IRAM_ATTR IRAM_ATTR
#else
#define MLINK_IRAM_ATTR
#endif
#endif
#include "mlink_msgtable.h"

// ---------------- helpers ----------------
uint16_t MLINK_IRAM_ATTR MlinkMav::crc(const uint8_t *d, uint16_t n, uint16_t c)
{
    for (uint16_t i = 0; i < n; i++)
    {
        uint8_t t = d[i] ^ (uint8_t)(c & 0xFF);
        t ^= (uint8_t)(t << 4);
        c = (c >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4);
    }
    return c;
}

bool MlinkMav::checkCrc(const uint8_t *f, uint16_t len, uint8_t crcExtra)
{
    // v2 unsigned: crc over bytes 1..9+plen, then crcExtra
    if (len < 12)
        return false;
    uint8_t plen = f[1];
    if (len < (uint16_t)(12 + plen))
        return false;
    uint16_t c = crc(f + 1, 9 + plen);
    c = crc(&crcExtra, 1, c);
    return f[10 + plen] == (c & 0xFF) && f[11 + plen] == (c >> 8);
}

static int msgIndex(uint32_t msgid)
{
    int lo = 0, hi = MLINK_MSG_COUNT - 1;
    while (lo <= hi)
    {
        int mid = (lo + hi) / 2;
        if (MLINK_MSGS[mid].msgid == msgid)
            return mid;
        if (MLINK_MSGS[mid].msgid < msgid)
            lo = mid + 1;
        else
            hi = mid - 1;
    }
    return -1;
}

static const uint8_t MLINK_DRAM_ATTR PAIRS[][2] = {{1, 1}, {255, 190}, {255, 0}, {1, 0}, {255, 1}, {1, 68}, {255, 68}, {1, 154}, {1, 100}};
static const uint8_t NPAIRS = sizeof(PAIRS) / 2;

static uint32_t fnv(uint32_t h, const uint8_t *d, uint16_t n)
{
    for (uint16_t i = 0; i < n; i++)
        h = (h ^ d[i]) * 16777619u;
    return h;
}

uint16_t mlinkEncodeRecord(const uint8_t *f, uint16_t len, uint8_t *rec, uint8_t &reliable, uint32_t &key, MlinkStats &st)
{
    int idx = -1;
    if (f[0] == 0xFD && !(f[2] & 0x01))
    {
        uint32_t msgid = f[7] | (f[8] << 8) | ((uint32_t)f[9] << 16);
        idx = msgIndex(msgid);
        if (idx >= 0 && !MlinkMav::checkCrc(f, len, MLINK_MSGS[idx].crcExtra))
        {
            st.framesBad++;
            return 0;
        }
    }
    if (idx < 0)
    {
        // v1, signed or unknown id: carry the frame verbatim on the reliable channel
        rec[0] = 0xFE;
        rec[1] = len & 0xFF;
        rec[2] = len >> 8;
        memcpy(rec + 3, f, len);
        reliable = 1;
        key = 0;
        st.rawFrames++;
        return len + 3;
    }
    const MlinkMsgInfo &mi = MLINK_MSGS[idx];
    uint8_t plen = f[1], sys = f[5], comp = f[6];
    uint16_t p = 0;
    if (idx < MLINK_REC_CRSF) // 0xFD..0xFF are record kinds, not table indices
        rec[p++] = (uint8_t)idx;
    else
    {
        rec[p++] = 0xFF;
        rec[p++] = f[7];
        rec[p++] = f[8];
        rec[p++] = f[9];
    }
    uint8_t pc = 0xFF;
    for (uint8_t i = 0; i < NPAIRS; i++)
        if (PAIRS[i][0] == sys && PAIRS[i][1] == comp)
            pc = i;
    rec[p++] = pc;
    if (pc == 0xFF)
    {
        rec[p++] = sys;
        rec[p++] = comp;
    }
    rec[p++] = plen;
    memcpy(rec + p, f + 10, plen);
    p += plen;

    reliable = mi.reliable;
    uint32_t h = 2166136261u;
    uint8_t hk[5] = {sys, comp, f[7], f[8], f[9]};
    h = fnv(h, hk, 5);
    if (mi.instOff != 0xFF)
    {
        uint8_t inst[16] = {0};
        for (uint8_t i = 0; i < mi.instLen && i < 16; i++)
            inst[i] = (mi.instOff + i < plen) ? f[10 + mi.instOff + i] : 0;
        h = fnv(h, inst, mi.instLen);
    }
    key = h;
    return p;
}

uint16_t mlinkRecordLen(const uint8_t *r, uint16_t avail)
{
    if (avail < 1)
        return 0;
    uint16_t p = 1;
    if (r[0] == 0xFE)
    {
        if (avail < 3)
            return 0;
        uint32_t pl = (uint32_t)r[1] | ((uint32_t)r[2] << 8);
        if (pl > 280)
            return 0;
        uint32_t l = 3u + pl;
        return avail >= l ? (uint16_t)l : 0;
    }
    if (r[0] == MLINK_REC_CRSF)
    {
        if (avail < 2)
            return 0;
        uint16_t l = 2 + r[1];
        return avail >= l ? l : 0;
    }
    if (r[0] == 0xFF)
        p += 3;
    if (avail < p + 1)
        return 0;
    if (r[p++] == 0xFF)
        p += 2;
    if (avail < p + 1)
        return 0;
    uint16_t l = p + 1 + r[p];
    return avail >= l ? l : 0;
}

uint8_t MlinkEgress::seqFor(uint8_t sys, uint8_t comp)
{
    uint16_t k = (sys << 8) | comp;
    for (uint8_t i = 0; i < seqN; i++)
        if (seqKey[i] == k)
            return seqVal[i]++;
    if (seqN < 16)
    {
        seqKey[seqN] = k;
        seqVal[seqN] = 1;
        seqN++;
    }
    return 0;
}

uint16_t MlinkEgress::decode(const uint8_t *r, uint16_t avail, uint8_t *f, uint16_t &flen)
{
    uint16_t rl = mlinkRecordLen(r, avail);
    if (!rl)
        return 0;
    if (r[0] == 0xFE)
    {
        if (rl < 3)
        {
            flen = 0;
            return rl;
        }
        flen = rl - 3;
        memcpy(f, r + 3, flen);
        return rl;
    }
    if (r[0] == MLINK_REC_CRSF || (r[0] != 0xFF && r[0] >= MLINK_MSG_COUNT))
    {
        flen = 0;
        return rl;
    }
    uint16_t p = 0;
    uint32_t msgid;
    uint8_t crcExtra;
    if (r[p] == 0xFF)
    {
        msgid = r[1] | (r[2] << 8) | ((uint32_t)r[3] << 16);
        p = 4;
        int idx = msgIndex(msgid);
        crcExtra = idx >= 0 ? MLINK_MSGS[idx].crcExtra : 0;
    }
    else
    {
        msgid = MLINK_MSGS[r[p]].msgid;
        crcExtra = MLINK_MSGS[r[p]].crcExtra;
        p = 1;
    }
    uint8_t sys, comp;
    uint8_t pc = r[p++];
    if (pc == 0xFF)
    {
        sys = r[p++];
        comp = r[p++];
    }
    else if (pc < sizeof(PAIRS) / sizeof(PAIRS[0]))
    {
        sys = PAIRS[pc][0];
        comp = PAIRS[pc][1];
    }
    else
    {
        flen = 0; // corrupt record (no encoder emits this pair code): drop it, keep the lane moving
        return rl;
    }
    uint8_t plen = r[p++];
    f[0] = 0xFD;
    f[1] = plen;
    f[2] = 0;
    f[3] = 0;
    f[4] = seqFor(sys, comp);
    f[5] = sys;
    f[6] = comp;
    f[7] = msgid & 0xFF;
    f[8] = (msgid >> 8) & 0xFF;
    f[9] = (msgid >> 16) & 0xFF;
    memcpy(f + 10, r + p, plen);
    uint16_t c = MlinkMav::crc(f + 1, 9 + plen);
    c = MlinkMav::crc(&crcExtra, 1, c);
    f[10 + plen] = c & 0xFF;
    f[11 + plen] = c >> 8;
    flen = 12 + plen;
    return rl;
}

// ---------------- reliable sender ----------------
uint16_t MlinkRelTx::allocBulk(uint16_t maxBytes)
{
    static const uint16_t sizes[] = {MLINK_REL_TX_BUF_LO, 49152, 40960, 32768, 16384, 4096};
    const uint16_t lim = maxBytes < MLINK_REL_TX_BUF_LO ? maxBytes : (uint16_t)MLINK_REL_TX_BUF_LO;
    for (uint16_t s : sizes)
    {
        if (s > lim)
            continue;
        uint8_t *m = (uint8_t *)malloc(s);
        if (m)
        {
            qLo.init(m, s);
            return s;
        }
    }
    qLo.init(nullptr, 0);
    return 0;
}

uint32_t MlinkRelTx::backlog() const { return (uint32_t)q.size() + qLo.size() + inflightBytes; }

bool MlinkRelTx::hasRetx() const
{
    for (const Seg &s : win)
        if (s.used && s.retx)
            return true;
    return false;
}

uint16_t MlinkRelTx::maxInflightChunkLen() const
{
    uint16_t m = 0;
    for (const Seg &s : win)
        if (s.used && (uint16_t)(s.len + 2) > m)
            m = (uint16_t)(s.len + 2);
    return m;
}

uint16_t MlinkRelTx::fill(uint8_t *out, uint16_t max, uint32_t stamp, MlinkStats &st, bool retxOnly)
{
    uint16_t w = 0;
    // retransmissions first, oldest seq first
    for (uint8_t k = 0; k < MLINK_WINDOW; k++)
    {
        Seg &s = win[(uint8_t)(nextSeq + k) % MLINK_WINDOW];
        if (!s.used || !s.retx || w + 2 + s.len > max)
            continue;
        out[w++] = (s.bulk ? MLINK_CHUNK_SEG_LO : MLINK_CHUNK_SEG) | s.seq;
        out[w++] = s.len;
        memcpy(out + w, s.data, s.len);
        w += s.len;
        s.retx = false;
        s.stamp = stamp;
        st.segRetx++;
    }
    if (retxOnly)
        return w;
    while ((q.size() || qLo.size()) && w + 3 <= max)
    {
        Seg &s = win[nextSeq % MLINK_WINDOW];
        if (s.used)
            break; // window full
        const bool bulk = q.size() == 0; // priority lane first
        uint16_t n = bulk ? qLo.size() : q.size();
        if (n > maxSeg)
            n = maxSeg;
        if (n > MLINK_SEG_MAX)
            n = MLINK_SEG_MAX;
        if (n > max - w - 2)
            n = max - w - 2;
        s.used = true;
        s.retx = false;
        s.bulk = bulk;
        s.seq = nextSeq;
        s.len = (uint8_t)n;
        s.stamp = stamp;
        if (bulk) { qLo.peek(s.data, n); qLo.drop(n); }
        else { q.peek(s.data, n); q.drop(n); }
        inflightBytes += n;
        nextSeq = (nextSeq + 1) % MLINK_SEQ_MOD;
        out[w++] = (bulk ? MLINK_CHUNK_SEG_LO : MLINK_CHUNK_SEG) | s.seq;
        out[w++] = s.len;
        memcpy(out + w, s.data, n);
        w += n;
        st.segSent++;
    }
    return w;
}

uint16_t MlinkRelTx::fillDup(uint8_t *out, uint16_t max, uint32_t stamp, MlinkStats &st)
{
    uint16_t w = 0;
    for (uint8_t k = 1; k <= MLINK_WINDOW; k++)
    {
        Seg &s = win[(uint8_t)(nextSeq + MLINK_SEQ_MOD - k) % MLINK_WINDOW]; // newest first
        if (!s.used || s.stamp == stamp || w + 2 + s.len > max)
            continue;
        out[w++] = (s.bulk ? MLINK_CHUNK_SEG_LO : MLINK_CHUNK_SEG) | s.seq;
        out[w++] = s.len;
        memcpy(out + w, s.data, s.len);
        w += s.len;
        st.segDupSent++;
    }
    return w;
}

void MlinkRelTx::onAck(uint8_t cum, uint16_t bitmap, uint32_t covered)
{
    const bool cumHeld = (bitmap & 0x8000u) != 0;
    const uint16_t sack = bitmap & 0x7FFFu;
    for (Seg &s : win)
    {
        if (!s.used)
            continue;
        uint8_t behind = (uint8_t)(cum - s.seq) % MLINK_SEQ_MOD;
        uint8_t ahead = (uint8_t)(s.seq - cum) % MLINK_SEQ_MOD;
        bool acked = (behind >= 1 && behind <= MLINK_WINDOW) || (ahead >= 1 && ahead <= 15 && (sack >> (ahead - 1)) & 1);
        if (acked)
        {
            s.used = false;
            inflightBytes -= s.len;
        }
        else if (ahead == 0 && cumHeld)
            continue; // receiver already holds cum in ro[next] (egress full); keep slot pinned without retransmitting
        else if (ahead <= 15 && s.stamp <= covered)
            s.retx = true; // the peer had the chance to see it and did not
    }
}

// ---------------- reliable receiver ----------------
void MlinkRelRx::onSegment(uint8_t seq, bool bulk, const uint8_t *d, uint8_t len, MlinkStats &st)
{
    if (len > MLINK_SEG_MAX)
        return; // malformed (a peer never cuts segments this long): ignore, the sender retransmits nothing useful
    uint8_t ahead = (uint8_t)(seq - next) % MLINK_SEQ_MOD;
    if (ahead >= MLINK_WINDOW)
    {
        st.segDupRx++;
        return;
    }
    Slot &s = ro[seq % MLINK_WINDOW];
    if (s.have)
    {
        st.segDupRx++;
        return;
    }
    s.have = true;
    s.bulk = bulk;
    s.len = len;
    memcpy(s.data, d, len);
    drain(st);
}

void MlinkRelTx::reset()
{
    memset(win, 0, sizeof(win));
    nextSeq = 0;
    inflightBytes = 0;
    q.drop(q.size());
    qLo.drop(qLo.size());
}

void MlinkRelRx::reset()
{
    memset(ro, 0, sizeof(ro));
    next = 0;
    out.drop(out.size());
    outLo.drop(outLo.size());
}

void MlinkEndpoint::onPeerSession(uint8_t s, uint8_t echo, bool peerAcked)
{
    // Ignore stale echoes of our own session from before a same-session (1/255) reboot: a peer cannot validly
    // echo mySess before we have sent it, nor via SESS_ECHO before we have learned its session.
    if (mySess && echo == mySess && (!sessSent || (!peerSess && peerAcked)))
        return;
    // A restarted peer picks a new random session, but 1 in 255 times the same one: then the tell is that it no
    // longer echoes ours, after having done so.
    const bool sameSessRestart = s == peerSess && peerKnewUs && echo == 0;
    if (s != peerSess || sameSessRestart)
    {
        if (peerSess)
        {
            // the peer restarted: start both reliable lanes over and send full stream copies
            relTx.reset();
            relRx.reset();
            streams.resetBases();
            streamRx.reset();
            sessResets++;
        }
        peerSess = s;
        peerKnewUs = false;
        if (mySess)
            sessAcked = false; // announce ours again until the (restarted) peer echoes it
    }
    if (echo == mySess)
    {
        sessAcked = true;
        peerKnewUs = mySess != 0;
    }
    // the peer still announces (its session was not echoed back yet): echo it in our next few packets. An answer
    // from a peer that is already acked needs none: replying to replies kept both ends announcing forever, and an RX
    // that heard the TX's session first could no longer tell the TX that it had restarted with the same session.
    if (!peerAcked)
        sessReply = 3;
}

void MlinkRelRx::drain(MlinkStats &st)
{
    while (ro[next % MLINK_WINDOW].have)
    {
        Slot &h = ro[next % MLINK_WINDOW];
        if (!(h.bulk ? outLo : out).push(h.data, h.len))
            break; // consumer slow, keep it (still acked as received)
        st.relBytesOut += h.len;
        h.have = false;
        next = (next + 1) % MLINK_SEQ_MOD;
    }
}

void MlinkRelRx::ack(uint8_t &cum, uint16_t &bitmap) const
{
    // Stop cum at next when ro[next] is held (output ring full): advancing past held slots lets the sender slide
    // past next + MLINK_WINDOW and trigger a retransmit/duplicate storm. Bit 15 (unused for WINDOW <= 16) tells the
    // sender cum is already held so it pins the window without retransmitting it.
    cum = next;
    bitmap = ro[next % MLINK_WINDOW].have ? 0x8000u : 0u;
    for (uint8_t i = 0; i < MLINK_WINDOW - 1; i++)
    {
        uint8_t sq = (cum + 1 + i) % MLINK_SEQ_MOD;
        if (ro[sq % MLINK_WINDOW].have)
            bitmap |= 1u << i;
    }
}

// ---------------- streams ----------------
uint16_t mlinkRecordHdrLen(const uint8_t *r)
{
    uint16_t p = (r[0] == 0xFF) ? 4 : 1;
    p += (r[p] == 0xFF) ? 3 : 1;
    return p + 1; // + len byte
}

// zero-run-length code: nonzero bytes literal, 0x00 followed by a run count (1..255)
static uint16_t zrleEncode(const uint8_t *in, uint16_t n, uint8_t *out, uint16_t room)
{
    uint16_t w = 0;
    for (uint16_t i = 0; i < n;)
    {
        if (in[i])
        {
            if (w + 1 > room)
                return 0xFFFF;
            out[w++] = in[i++];
            continue;
        }
        uint16_t j = i;
        while (j < n && in[j] == 0 && j - i < 255)
            j++;
        if (w + 2 > room)
            return 0xFFFF;
        out[w++] = 0;
        out[w++] = (uint8_t)(j - i);
        i = j;
    }
    return w;
}

static bool zrleDecode(const uint8_t *in, uint16_t n, uint8_t *out, uint16_t outLen)
{
    uint16_t o = 0;
    memset(out, 0, outLen);
    for (uint16_t i = 0; i < n;)
    {
        if (in[i])
        {
            if (o >= outLen)
                return false;
            out[o++] = in[i++];
        }
        else
        {
            if (i + 1 >= n)
                return false;
            o += in[i + 1];
            i += 2;
            if (o > outLen)
                return false;
        }
    }
    return true;
}

void MlinkStreams::put(uint32_t key, const uint8_t *rec, uint16_t len, uint32_t now, MlinkStats &st)
{
    Ent *slot = nullptr, *freeE = nullptr, *oldIdle = nullptr, *oldPend = nullptr;
    uint16_t used = 0;
    for (Ent &x : e)
    {
        used += x.used;
        if (x.used && x.key == key)
        {
            slot = &x;
            break;
        }
        if (!x.used)
        {
            if (!freeE)
                freeE = &x;
        }
        else if (!x.pending)
        {
            if (!oldIdle || x.t < oldIdle->t)
                oldIdle = &x;
        }
        else if (!oldPend || x.since < oldPend->since)
            oldPend = &x;
    }
    st.strIn++;
    if (!e.n)
        return; // no slot table (out of memory at start)
    if (!slot && freeE && used + 1 > st.strSlotsHi)
        st.strSlotsHi = used + 1;
    if (slot)
    {
        if (slot->pending)
            st.strSuperseded++;
    }
    else
    {
        slot = freeE ? freeE : (oldIdle ? oldIdle : oldPend);
        if (slot == oldPend && slot)
            st.strEvicted++;
        // new key in this slot: the receiver's versions belong to the old key
        slot->ver = 0;
        slot->baseVer = -1;
        slot->sentFlag = false;
    }
    if (!slot->used || !slot->pending)
        slot->since = now; // a superseded copy keeps its place in the queue (else fast streams starve)
    {
        // importance: what a GCS HUD / map needs first when the link cannot carry everything
        uint32_t id = rec[0] == 0xFF ? (rec[1] | (rec[2] << 8) | ((uint32_t)rec[3] << 16)) : MLINK_MSGS[rec[0]].msgid;
        slot->prio = (id == 30 || id == 33) ? 4                                  // ATTITUDE, GLOBAL_POSITION_INT
                     : (id == 0) ? 3                                             // HEARTBEAT
                     : (id == 1 || id == 74 || id == 24 || id == 147) ? 2        // SYS_STATUS, VFR_HUD, GPS_RAW_INT, BATTERY_STATUS
                     : 1;
    }
    slot->used = true;
    slot->pending = true;
    slot->key = key;
    slot->t = now; // age = time the newest copy waited before going on air
    if (len > st.strRecHi) st.strRecHi = len;
    slot->len = (uint8_t)len;
    memcpy(slot->rec, rec, len);
}

// size (and, with commit, bytes) of the chunk for this entry: delta when it is smaller and the base is safe to use
uint16_t MlinkStreams::encode(Ent &x, uint8_t slot, uint8_t *out, uint16_t room, MlinkStats &st, bool commit)
{
    const uint16_t hl = mlinkRecordHdrLen(x.rec);
    const uint8_t pl = x.rec[hl - 1];
    const uint8_t *pay = x.rec + hl;
    const uint8_t ver = (x.ver + 1) & 15;
    const uint8_t back = (uint8_t)((ver - x.baseVer) & 15);
    uint8_t tmp[MLINK_DELTA_MAXPL * 2 + 4];
    uint16_t dsz = 0xFFFF;
    if (deltaEnabled && x.baseVer >= 0 && pl <= MLINK_DELTA_MAXPL && back >= 1 && back < MLINK_DELTA_VERS)
    {
        uint8_t xr[MLINK_DELTA_MAXPL];
        for (uint8_t i = 0; i < pl; i++)
            xr[i] = pay[i] ^ (i < x.baseLen ? x.base[i] : 0);
        uint8_t n = pl;
        while (n && xr[n - 1] == 0)
            n--; // trailing zeros are implied
        uint16_t z = zrleEncode(xr, n, tmp + 2, sizeof(tmp) - 2);
        if (z != 0xFFFF && z <= 255)
        {
            tmp[0] = (uint8_t)z;
            tmp[1] = pl;
            dsz = 2 + z;
        }
    }
    const bool useDelta = dsz < x.len;
    const uint16_t sz = 2 + (useDelta ? dsz : x.len);
    if (!commit || sz > room)
        return sz;
    out[0] = MLINK_CHUNK_STREAM | slot;
    out[1] = (uint8_t)((useDelta ? 0x80 : 0) | ((back & 7) << 4) | ver);
    if (useDelta)
        memcpy(out + 2, tmp, dsz);
    else
        memcpy(out + 2, x.rec, x.len);
    x.ver = ver;
    x.sentVer = ver;
    x.sentLen = pl <= MLINK_DELTA_MAXPL ? pl : 0;
    x.sentFlag = pl <= MLINK_DELTA_MAXPL;
    if (x.sentFlag)
        memcpy(x.sent, pay, pl);
    if (useDelta)
        st.strDelta++;
    else
    {
        st.strFull++;
        x.baseVer = -1; // the receiver restarts this slot's history on a full copy: old bases are gone
    }
    st.strBytes += sz;
    st.strRawBytes += 1 + x.len;
    return sz;
}

uint16_t MlinkStreams::fill(uint8_t *out, uint16_t max, uint32_t now, MlinkStats &st)
{
    uint16_t w = 0;
    for (;;)
    {
        // the pending entry that has waited longest (weighted by importance) and still fits
        int best = -1;
        uint32_t bestScore = 0;
        for (int i = 0; i < e.n; i++)
        {
            Ent &x = e[i];
            if (!x.used || !x.pending)
                continue;
            const uint32_t waited = now - x.since + 1;
            const uint32_t score = prioEnabled ? waited * x.prio : waited;
            if (best >= 0 && score <= bestScore)
                continue;
            if (w + encode(x, i, nullptr, 0, st, false) <= max)
            {
                best = i;
                bestScore = score;
            }
        }
        if (best < 0)
            return w;
        Ent &b = e[best];
        w += encode(b, best, out + w, max - w, st, true);
        b.pending = false;
        st.strSent++;
        st.strAgeSumMs += now - b.t;
    }
}

void MlinkStreams::resetBases()
{
    for (Ent &x : e)
    {
        x.baseVer = -1;
        x.sentFlag = false;
    }
}

void MlinkStreams::onLastPacketAck(bool got)
{
    for (Ent &x : e)
    {
        if (!x.used || !x.sentFlag)
            continue;
        if (got)
        {
            x.baseVer = x.sentVer;
            x.baseLen = x.sentLen;
            memcpy(x.base, x.sent, x.sentLen);
        }
        x.sentFlag = false;
    }
}

uint16_t MlinkStreams::pendingBytes() const
{
    uint16_t n = 0;
    for (const Ent &x : e)
        if (x.used && x.pending)
            n += 2 + x.len;
    return n;
}

uint16_t MlinkStreamRx::onChunk(const uint8_t *c, uint16_t avail, uint8_t *recOut, uint16_t &recLen, MlinkStats &st)
{
    recLen = 0;
    if (avail < 3)
        return 0;
    const uint8_t slot = c[0] & 0x3F;
    const uint8_t V = c[1];
    const bool isDelta = V & 0x80;
    const uint8_t ver = V & 15, back = (V >> 4) & 7;
    if (slot >= nSlots)
        return 0;
    Ver *ring = r[slot].v;
    if (!isDelta)
    {
        st.dbgFullRx++;
    }
    if (!isDelta)
    {
        if (c[2] == 0xFE || c[2] == MLINK_REC_CRSF)
            return 0;
        uint16_t rl = mlinkRecordLen(c + 2, avail - 2);
        if (!rl || rl > 300)
            return 0;
        memcpy(recOut, c + 2, rl);
        recLen = rl;
        // a full copy restarts the slot's history
        for (uint8_t i = 0; i < MLINK_DELTA_VERS; i++)
            ring[i].valid = false;
        const uint16_t hl = mlinkRecordHdrLen(c + 2);
        const uint8_t pl = c[2 + hl - 1];
        if (pl <= MLINK_DELTA_MAXPL && hl <= sizeof(ring[0].hdr))
        {
            Ver &n = ring[0];
            n.valid = true;
            n.ver = ver;
            n.hl = hl;
            n.len = pl;
            memcpy(n.hdr, c + 2, hl);
            memcpy(n.data, c + 2 + hl, pl);
            r[slot].nextIns = 1;
        }
        return 2 + rl;
    }
    const uint8_t dlen = c[2];
    if (avail < 4 + dlen)
        return 0;
    const uint8_t pl = c[3];
    const uint8_t baseVer = (ver - back) & 15;
    Ver *base = nullptr;
    for (uint8_t i = 0; i < MLINK_DELTA_VERS; i++)
        if (ring[i].valid && ring[i].ver == baseVer)
            base = &ring[i];
    st.dbgDeltaRx++;
    if (!base || pl > MLINK_DELTA_MAXPL)
    {
        uint32_t rv = 0;
        for (uint8_t i = 0; i < MLINK_DELTA_VERS; i++)
            rv = (rv << 4) | (ring[i].valid ? ring[i].ver : 0xF);
        st.dbgMissInfo = ((uint32_t)slot << 24) | ((uint32_t)ver << 20) | ((uint32_t)back << 16) | rv;
        st.deltaMiss++;
        return 4 + dlen;
    }
    uint8_t xr[MLINK_DELTA_MAXPL];
    if (!zrleDecode(c + 4, dlen, xr, pl))
    {
        st.deltaMiss++;
        return 4 + dlen;
    }
    Ver nv;
    nv.valid = true;
    nv.ver = ver;
    nv.hl = base->hl;
    nv.len = pl;
    memcpy(nv.hdr, base->hdr, base->hl);
    nv.hdr[nv.hl - 1] = pl;
    for (uint8_t i = 0; i < pl; i++)
        nv.data[i] = xr[i] ^ (i < base->len ? base->data[i] : 0);
    memcpy(recOut, nv.hdr, nv.hl);
    memcpy(recOut + nv.hl, nv.data, pl);
    recLen = nv.hl + pl;
    // store, replacing a stale copy of the same version first, else the oldest
    uint8_t at = r[slot].nextIns % MLINK_DELTA_VERS;
    for (uint8_t i = 0; i < MLINK_DELTA_VERS; i++)
        if (ring[i].valid && ring[i].ver == ver)
            at = i;
    if (&ring[at] == base)
        at = (at + 1) % MLINK_DELTA_VERS; // never overwrite the base we just used
    ring[at] = nv;
    r[slot].nextIns = at + 1;
    return 4 + dlen;
}

// ---------------- endpoint ----------------
uint8_t mlinkBacklogEncode(uint32_t b) { return b == 0 ? 0 : (b >= 255 * 16 ? 255 : (uint8_t)((b + 15) / 16)); }
uint32_t mlinkBacklogDecode(uint8_t c) { return (uint32_t)c * 16; }

void MlinkEndpoint::ingress(const uint8_t *d, uint32_t n, uint32_t now)
{
    mav.parse(d, n, [&](const uint8_t *f, uint16_t len) {
        uint8_t rec[300];
        uint8_t rel;
        uint32_t key;
        st.framesIn++;
#if MLINK_LOCAL_CMDS
        // bench: COMMAND_LONG 31010..31014 to component 68 (rate pin, injected loss, burst source, multi-radio, path)
        if (ground && f[0] == 0xFD && !(f[2] & 0x01) && f[7] == 76 && f[8] == 0 && f[9] == 0 && f[1] >= 32 && f[10 + 31] == 68)
        {
            const int ci = msgIndex(76);
            if (ci < 0 || !MlinkMav::checkCrc(f, len, MLINK_MSGS[ci].crcExtra))
            {
                st.framesBad++;
                return;
            }
            const uint16_t cmd = f[10 + 28] | (f[10 + 29] << 8);
            if (cmd == 31010 || cmd == 31011 || cmd == 31012 || cmd == 31013 || cmd == 31014)
            {
                float p1, p2, p3;
                memcpy(&p1, f + 10, 4);
                memcpy(&p2, f + 14, 4);
                memcpy(&p3, f + 18, 4);
                if (cmd == 31014)
                {
                    localDynCmd = (int8_t)(p2 < 0 ? -1 : p2 > 0 ? 1 : 0);
                    localPwrCmd = (int8_t)(p3 < 0 ? -1 : p3 > 7 ? 7 : p3);
                    float p4;
                    memcpy(&p4, f + 22, 4);
                    localDnOffCmd = (int8_t)(p4 < -60 ? -60 : p4 > 60 ? 60 : p4);
                    localPathCmd = (int16_t)(p1 < 0 ? 0 : p1 > 160 ? 160 : p1);
                }
                else if (cmd == 31010)
                    localRateCmd = (int16_t)p1;
                else if (cmd == 31011)
                    localLossCmd = (int8_t)(p1 < 0 ? 0 : p1 > 100 ? 100 : p1);
                else if (cmd == 31013)
                    localMrCmd = (int8_t)(p1 < 0 ? 0 : p1 > 2 ? 2 : p1);
                else
                {
                    localBurstPct = (int8_t)(p2 < 0 ? 0 : p2 > 100 ? 100 : p2);
                    localBurstUs = (int32_t)(p1 < 0 ? 0 : p1);
                }
                return; // ours, not the FC's
            }
        }
#endif
        uint16_t rl = mlinkEncodeRecord(f, len, rec, rel, key, st);
        if (!rl)
            return;
        if (rel || rl > MLINK_STREAM_REC_MAX)
        {
            if (relTx.push(rec, rl, rel == 2))
                st.relBytesIn += rl;
            else
                st.relDropFull++;
        }
        else
            streams.put(key, rec, rl, now, st);
    });
}

uint16_t MlinkEndpoint::buildPacket(uint8_t *pkt, uint16_t maxLen, uint32_t now, uint8_t grantOut, uint8_t slot)
{
    uint8_t cum;
    uint16_t bm;
    relRx.ack(cum, bm);
    const uint32_t stamp = ++txStamp;
    uint16_t h = extHdr;
    if (ground)
        pkt[h++] = grantOut;
    st.dbgTxCum = cum;
    st.dbgNextSeq = relTx.nextSeqNo();
    // bit 7: "I received your last packet" (confirms its stream versions as delta bases)
    // bit 6: "I missed a delta": the peer drops its bases and sends full copies
    if (slot)
    {
        // B: no packet-level bits (the peer ignores them in B anyway), and A's pending confirmation stays pending
        pkt[h++] = cum;
    }
    else
    {
        if (st.deltaMiss != lastMissSeen)
        {
            lastMissSeen = st.deltaMiss;
            deltaResetReq = true;
        }
        pkt[h++] = cum | (rxSinceTx ? 0x80 : 0) | (deltaResetReq ? 0x40 : 0);
        rxSinceTx = false;
        deltaResetReq = false;
        // only the packet built just before this one can be confirmed: anything still waiting was never acked
        streams.onLastPacketAck(false);
    }
    pkt[h++] = bm & 0xFF;
    pkt[h++] = bm >> 8;
    if (!ground)
        pkt[h++] = mlinkBacklogEncode(backlogBytes() + sessChunkLen()); // a pending session chunk needs a grant too
    if (maxLen < h + 2)
        return h + 2; // header only; caller sized it
    uint16_t body = maxLen - h - 2, w = 0;
    uint8_t *b = pkt + h;
    if (slot)
    {
        // Never emit reliable segments in slot B while a session handshake is incomplete; if a caller sends B
        // anyway, carry SESS so a surviving peer resets before processing B's header ACK (fixes cross-session splice).
        if (mySess && (!sessAcked || sessGated()))
        {
            if (body >= 3u)
            {
                b[w++] = MLINK_CHUNK_SESS;
                b[w++] = mySess;
                b[w++] = peerSess;
                sessSent = true;
            }
            st.pktTx++;
            return h + w + 2;
        }
        // B: retransmissions, then new reliable segments (no streams: their delta bases need A's ack bit)
        relTx.maxSeg = pol.segMax ? (pol.segMax > 4 ? pol.segMax - 2 : 2) : MLINK_SEG_MAX;
        if (relTx.maxSeg > MLINK_SEG_MAX)
            relTx.maxSeg = MLINK_SEG_MAX;
        if (pol.retxFirst)
            w += relTx.fill(b + w, body - w, stamp, st, true);
        w += relTx.fill(b + w, body - w, stamp, st);
        st.pktTx++;
        return h + w + 2;
    }
    if (ctrlOutLen && body >= ctrlOutLen + 2u)
    {
        b[w++] = MLINK_CHUNK_CTRL;
        b[w++] = ctrlOutLen;
        memcpy(b + w, ctrlOut, ctrlOutLen);
        w += ctrlOutLen;
    }
    if (mySess && (!sessAcked || sessReply) && body >= w + 3u)
    {
        b[w++] = sessAcked ? MLINK_CHUNK_SESS_ECHO : MLINK_CHUNK_SESS;
        b[w++] = mySess;
        b[w++] = peerSess;
        if (!sessAcked)
            sessSent = true;
        if (sessReply)
            sessReply--;
    }
    // retransmissions first, with the whole body: a missing segment holds up the peer's whole window
    if (pol.retxFirst)
        w += relTx.fill(b + w, body - w, stamp, st, true);
    relTx.maxSeg = pol.segMax ? (pol.segMax > 4 ? pol.segMax - 2 : 2) : MLINK_SEG_MAX;
    if (relTx.maxSeg > MLINK_SEG_MAX)
        relTx.maxSeg = MLINK_SEG_MAX;
    bool relWaiting = relTx.backlog() > 0, strWaiting = streams.pendingBytes() > 0;
    uint16_t wRel = w, wStr = 0;
    if (relWaiting && strWaiting)
    {
        // Share the link over time, not inside each packet: whichever class is behind its long-run share goes
        // first and may use the whole body. (A per-packet cap left stream chunks no room once records were bigger
        // than the leftover, starving telemetry for the whole of a param download.)
        const bool relFirst = (uint64_t)shareRel * 100 < (uint64_t)(shareRel + shareStr) * pol.relSharePct;
        if (relFirst)
        {
            uint16_t r = relTx.fill(b + w, body - w, stamp, st); w += r; wRel += r;
            uint16_t s = streams.fill(b + w, body - w, now, st); w += s; wStr += s;
        }
        else
        {
            uint16_t s = streams.fill(b + w, body - w, now, st); w += s; wStr += s;
            uint16_t r = relTx.fill(b + w, body - w, stamp, st); w += r; wRel += r;
        }
    }
    else
    {
        uint16_t r = relTx.fill(b + w, body - w, stamp, st); w += r; wRel += r;
        uint16_t s = streams.fill(b + w, body - w, now, st); w += s; wStr += s;
    }
    if (pol.dupSpare && body > w + 3)
        w += relTx.fillDup(b + w, body - w, stamp, st);
    if (relWaiting && strWaiting)
    {
        shareRel = shareRel - (shareRel >> 4) + wRel * 16u;
        shareStr = shareStr - (shareStr >> 4) + wStr * 16u;
    }
    st.pktTx++;
    return h + w + 2; // + CRC16
}

void MlinkEndpoint::deliverLane(MlinkRing<MLINK_REL_RX_BUF> &ring)
{
    uint8_t *tmp = scrA, *f = scrB;
    for (;;)
    {
        uint16_t n = ring.peek(tmp, sizeof(scrA));
        if (n && tmp[0] == MLINK_REC_CRSF)
        {
            const uint16_t rl = mlinkRecordLen(tmp, n);
            if (!rl)
                return;
            if (crsfIn.free() < rl - 1)
                return; // glue slow; leave it queued
            crsfIn.push(tmp + 1, rl - 1); // [len][frame]
            ring.drop(rl);
            continue;
        }
        uint16_t fl = 0;
        // A raw MAVLink 1/2 record is at most 3 + 280 bytes. A longer length, or a full scratch buffer that still
        // holds no complete record, can only be a lane that lost its framing (it would block the lane for good):
        // flush it, the MAVLink side resyncs on the next record.
        if ((n >= 3 && tmp[0] == 0xFE && (tmp[1] | (tmp[2] << 8)) > 280) || (n >= sizeof(scrA) && !mlinkRecordLen(tmp, n)))
        {
            ring.drop(ring.size());
            st.relFlush++;
            return;
        }
        uint16_t used = eg.decode(tmp, n, f, fl);
        if (!used)
            return;
        if (egress.free() < fl)
            return; // serial side slow; leave it queued
        egress.push(f, fl);
        st.framesOut++;
        ring.drop(used);
    }
}

bool MlinkEndpoint::sendCrsf(const uint8_t *frame, uint8_t len)
{
    uint8_t rec[2 + 255];
    rec[0] = MLINK_REC_CRSF;
    rec[1] = len;
    memcpy(rec + 2, frame, len);
    return relTx.push(rec, (uint16_t)(len + 2), false);
}

uint8_t MlinkEndpoint::recvCrsf(uint8_t *out, uint8_t max)
{
    uint8_t len;
    if (!crsfIn.size() || !crsfIn.peek(&len, 1) || crsfIn.size() < 1u + len)
        return 0;
    crsfIn.drop(1);
    if (len > max)
    {
        crsfIn.drop(len); // never fits the caller: drop it
        return 0;
    }
    crsfIn.peek(out, len);
    crsfIn.drop(len);
    return len;
}

void MlinkEndpoint::deliverRel()
{
    deliverLane(relRx.out);
    deliverLane(relRx.outLo);
    if (pol.drainHeld)
    {
        relRx.drain(st); // segments held because a ring was full
        deliverLane(relRx.out);
        deliverLane(relRx.outLo);
    }
}

void MlinkEndpoint::onPacket(const uint8_t *pkt, uint16_t len, uint32_t now, uint8_t slot)
{
    (void)now;
    if (len < (uint16_t)(peerExtHdr + 6))
        return;
    uint16_t h = peerExtHdr;
    if (!ground)
        lastGrant = pkt[h++];
    uint8_t cum = pkt[h++];
    if (!slot)
    {
        peerGotLast = cum & 0x80;
        if (cum & 0x80)
            st.dbgAckBits++;
        streams.onLastPacketAck(cum & 0x80);
#if !defined(MLINK_TEST_NO_DELTA_RESET)
        if (cum & 0x40)
#else
        if (false)
#endif
        {
            streams.resetBases();
            st.deltaResets++;
        }
        rxSinceTx = true; // "got your last" refers to A
    }
    cum &= 0x3F;
    uint16_t bm = pkt[h] | (pkt[h + 1] << 8);
    h += 2;
    if (ground)
        peerBacklog = mlinkBacklogDecode(pkt[h++]);
    st.dbgRxCum = cum;
    st.dbgRxBm = bm;
    st.pktRx++;
    uint16_t end = len - 2, i = h;
    while (i < end)
    {
        uint8_t c = pkt[i];
        uint8_t kind = c & 0xC0;
        if (c == MLINK_CHUNK_END)
            break;
        if (c == MLINK_CHUNK_CTRL)
        {
            if (i + 1 >= end)
                break;
            uint8_t cl = pkt[i + 1];
            if (i + 2 + cl > end || cl > sizeof(ctrlIn))
                break;
            memcpy(ctrlIn, pkt + i + 2, cl);
            ctrlInLen = cl;
            ctrlInNew = true;
            i += 2 + cl;
            continue;
        }
        if (c == MLINK_CHUNK_SESS || c == MLINK_CHUNK_SESS_ECHO)
        {
            if (i + 3 > end)
                break;
            onPeerSession(pkt[i + 1], pkt[i + 2], c == MLINK_CHUNK_SESS_ECHO);
            i += 3;
            continue;
        }
        if (kind == MLINK_CHUNK_SEG || kind == MLINK_CHUNK_SEG_LO)
        {
            if (i + 1 >= end)
                break;
            uint8_t sl = pkt[i + 1];
            if (i + 2 + sl > end)
                break;
            if (!sessGated())
                relRx.onSegment(c & 0x3F, kind == MLINK_CHUNK_SEG_LO, pkt + i + 2, sl, st);
            i += 2 + sl;
        }
        else if (kind == MLINK_CHUNK_STREAM)
        {
            uint8_t *rec = scrA, *f = scrB;
            uint16_t recLen, fl;
            uint16_t used = streamRx.onChunk(pkt + i, end - i, rec, recLen, st);
            if (!used)
                break;
            if (recLen && eg.decode(rec, recLen, f, fl) && egress.free() >= fl)
            {
                egress.push(f, fl);
                st.framesOut++;
            }
            i += used;
        }
        else
            break;
    }
    // Acks last: a session chunk above may have just reset our sender (a restarted peer acks nothing of the old
    // session), and until we know the peer's session its acks may describe a sender state that no longer exists.
    if (!sessGated())
        relTx.onAck(cum, bm, txStamp);
    else
        st.sessGatedPkts++;
    deliverRel();
}

// ---------------- flow gate toward the FC (air side) ----------------
void MlinkEndpoint::flowTick(uint32_t now)
{
    if (ground || !pol.flowGate)
        return;
    // the threshold is checked on every call: at 460800 baud the FC can push ~46 KB/s, so a once-a-second check
    // lets a single FTP burst overrun the bulk lane before the gate closes. A state change reports at once.
    const uint32_t bl = relTx.backlog();
    const bool wasClosed = flowClosed;
    if (bl > pol.flowHi)
        flowClosed = true;
    else if (bl < pol.flowLo)
        flowClosed = false;
    if (flowClosed == wasClosed && (int32_t)(now - flowNext) < 0)
        return;
    uint8_t txbuf;
    if (flowClosed) { txbuf = 30; flowNext = now + 1000; }
    else if (flowSlowMs) { txbuf = 93; flowNext = now + 100; }
    else { txbuf = 100; flowNext = now + 1000; }
    if (txbuf < 50) { if (flowSlowMs < 2000) flowSlowMs += 20; }
    else if (txbuf > 90 && txbuf <= 95) flowSlowMs = flowSlowMs > 20 ? flowSlowMs - 20 : 0;
    lastTxbuf = txbuf;
    // RADIO_STATUS (109), sysid 51 / compid 68 like a SiK radio. Wire order: rxerrors u16, fixed u16, rssi, remrssi,
    // txbuf, noise, remnoise
    uint8_t f[12 + 9];
    const uint8_t pl[9] = {0, 0, 0, 0, flowRssi, flowRemRssi, txbuf, 255, 255};
    f[0] = 0xFD; f[1] = 9; f[2] = 0; f[3] = 0; f[4] = flowSeq++; f[5] = 51; f[6] = 68;
    f[7] = 109; f[8] = 0; f[9] = 0;
    memcpy(f + 10, pl, 9);
    uint16_t c = MlinkMav::crc(f + 1, 9 + 9);
    const uint8_t extra = 185;
    c = MlinkMav::crc(&extra, 1, c);
    f[19] = c & 0xFF; f[20] = c >> 8;
    if (egress.free() >= sizeof(f))
        egress.push(f, sizeof(f));
}
