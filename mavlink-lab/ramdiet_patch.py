"""RAM diet (no behaviour change on ArduPilot traffic):
- stream slots per direction: the air side sends FC telemetry (ArduPilot uses ~30 keys), the ground side sends GCS
  streams (1-2 keys). Was 48 send + 48 receive slots on both ends; now 40/8 sized by role, heap-allocated.
- stream record cap 200 -> 96 B (longest ArduPilot stream record seen: 50 B; longer ones already go reliable).
- ARQ segment payload 250 -> MLINK_SEG_MAX 120 B (packets are <= 128 B on the air).
"""
import os
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "lib", "MLINK")


def rep(fn, old, new, count=1):
    p = os.path.join(ROOT, fn)
    s = open(p, encoding="utf-8", newline="").read()
    nl = "\r\n" if "\r\n" in s else "\n"
    o, n = old.replace("\n", nl), new.replace("\n", nl)
    assert s.count(o) == count, (fn, s.count(o), old[:70])
    open(p, "w", encoding="utf-8", newline="").write(s.replace(o, n))


# ---- sizes
rep("mlink.h", "#define MLINK_STREAM_SLOTS 48\n", """#define MLINK_STREAM_SLOTS 64 // wire limit (6-bit slot); actual counts below, by direction
#ifndef MLINK_SLOTS_AIR
#define MLINK_SLOTS_AIR 40 // streams the air side sends (FC telemetry: ArduPilot uses ~30 keys)
#endif
#ifndef MLINK_SLOTS_GND
#define MLINK_SLOTS_GND 8  // streams the ground side sends (GCS heartbeat, RC override, ...)
#endif
#ifndef MLINK_SEG_MAX
#define MLINK_SEG_MAX 120  // largest ARQ segment payload (air packets are <= 128 B)
#endif
""")
rep("mlink.h", "#define MLINK_STREAM_REC_MAX 200\n", "#define MLINK_STREAM_REC_MAX 96 // longer telemetry records go on the reliable lane\n")
rep("mlink.h", "uint8_t seq; uint8_t len; uint32_t stamp; uint8_t data[250]; };", "uint8_t seq; uint8_t len; uint32_t stamp; uint8_t data[MLINK_SEG_MAX]; };")
rep("mlink.h", "struct Slot { bool have, bulk; uint8_t len; uint8_t data[250]; };", "struct Slot { bool have, bulk; uint8_t len; uint8_t data[MLINK_SEG_MAX]; };")
rep("mlink.cpp", "relTx.maxSeg = pol.segMax ? (pol.segMax > 4 ? pol.segMax - 2 : 2) : 250;",
    "relTx.maxSeg = pol.segMax ? (pol.segMax > 4 ? pol.segMax - 2 : 2) : MLINK_SEG_MAX;\n    if (relTx.maxSeg > MLINK_SEG_MAX)\n        relTx.maxSeg = MLINK_SEG_MAX;")
rep("mlink.h", "    uint16_t maxSeg = 250;", "    uint16_t maxSeg = MLINK_SEG_MAX;")

# ---- streams: heap-allocated slot tables
rep("mlink.h", """    uint16_t encode(Ent &x, uint8_t slot, uint8_t *out, uint16_t room, MlinkStats &st, bool commit);
    Ent e[MLINK_STREAM_SLOTS];
};""", """    uint16_t encode(Ent &x, uint8_t slot, uint8_t *out, uint16_t room, MlinkStats &st, bool commit);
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
};""")
rep("mlink.h", """    struct Ver { bool valid; uint8_t ver, hl, len; uint8_t hdr[8]; uint8_t data[MLINK_DELTA_MAXPL]; };
    Ver v[MLINK_STREAM_SLOTS][MLINK_DELTA_VERS];
    uint8_t nextIns[MLINK_STREAM_SLOTS];
};""", """    struct Ver { bool valid; uint8_t ver, hl, len; uint8_t hdr[8]; uint8_t data[MLINK_DELTA_MAXPL]; };
    struct Ring { Ver v[MLINK_DELTA_VERS]; uint8_t nextIns; };
    Ring *r = nullptr;
    uint8_t nSlots = 0;

public:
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
};""")
rep("mlink.h", """    explicit MlinkEndpoint(bool isGround) : extHdr(isGround ? 11 : 5), peerExtHdr(isGround ? 5 : 11), ground(isGround)
    {""", """    explicit MlinkEndpoint(bool isGround) : extHdr(isGround ? 11 : 5), peerExtHdr(isGround ? 5 : 11), ground(isGround)
    {
        // stream tables by direction: we send our side's streams and receive the peer's
        streams.init(isGround ? MLINK_SLOTS_GND : MLINK_SLOTS_AIR);
        streamRx.init(isGround ? MLINK_SLOTS_AIR : MLINK_SLOTS_GND);""")
rep("mlink.cpp", "        for (int i = 0; i < MLINK_STREAM_SLOTS; i++)\n        {\n            Ent &x = e[i];",
    "        for (int i = 0; i < e.n; i++)\n        {\n            Ent &x = e[i];")
rep("mlink.cpp", """    st.strIn++;
    if (!slot && freeE""", """    st.strIn++;
    if (!e.n)
        return; // no slot table (out of memory at start)
    if (!slot && freeE""")
rep("mlink.cpp", """    if (slot >= MLINK_STREAM_SLOTS)
        return 0;
    Ver *ring = v[slot];""", """    if (slot >= nSlots)
        return 0;
    Ver *ring = r[slot].v;""")
rep("mlink.cpp", "            nextIns[slot] = 1;", "            r[slot].nextIns = 1;")
rep("mlink.cpp", "    uint8_t at = nextIns[slot] % MLINK_DELTA_VERS;", "    uint8_t at = r[slot].nextIns % MLINK_DELTA_VERS;")
rep("mlink.cpp", "    nextIns[slot] = at + 1;", "    r[slot].nextIns = at + 1;")
print("patched")
