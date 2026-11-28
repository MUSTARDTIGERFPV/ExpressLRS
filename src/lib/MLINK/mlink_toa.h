#pragma once
// LoRa time-on-air, per Semtech reference drivers (sx126x_driver, SWDR001 lr11xx, SWDR005 sx128x, LoRaMac-node sx1276).
//   Nsym = 8 + ceil(max(0, 8PL + 16CRC - 4SF + 20H + 8*[SF>=7]) / (4SF)) * (CR+4)      (normal CR, no LDRO)
//   ToA  = (Npre + P + Nsym) * 2^SF/BW,  P = 4.25 (SX127x all SF, SX126x/LR SF>=7) or 6.25 (SX126x/LR11xx/SX128x SF5/6)
// Long interleaving, d = 5/6/8 for LI 4/5, 4/6, 4/8 (CRC off; no LDRO, which the 2.4 GHz rungs never need):
//   SX128x:  Nsym = ceil((8PL*d + 64*[SF>=7] + 20d*H) / (4SF))      (bench-fitted on SX1280; ~1.3 symbols short at SF8)
//   LR11xx:  SWDR001 lr11xx_radio_get_lora_time_on_air_numerator(), long_interleaving branch:
//            explicit: Nsym = 8 + ceil(max(0, 8PL - Hb) * d / (4SF)), Hb = (4SF + 8*[SF<=6] - 28) & ~7, capped at 8PL
//                      (Hb = 0 for SF5..SF8: the header symbols carry no payload bits in LI)
//            implicit: S = SF - 2 + 2*[SF<=6]; Nsym = ceil(8PL*d / (4S)) if 8PL*d <= 28S,
//                      else ceil((32SF + 8PL*d - 32S) / (4SF))
//   LR20xx:  assumed to be the LR11xx formula. Semtech's lr20xx driver was not reachable when this was written and
//            the LR20xx datasheet (rev 2.1) gives no LoRa ToA formula, so this is unverified;
//            mavlink-lab/LR-PORT-BENCH.md has the measurement that settles it.
//   The preamble/sync term P is the same on all three (SWDR001: preamble + 4 + 2*[SF<=6], plus the 1/4 symbol).
#include <cstdint>

enum class MlinkChip : uint8_t { SX127x, SX126x, LR11xx, SX128x, LR20xx };

static inline int32_t mlinkCeilDivI(int32_t a, int32_t b) { return a <= 0 ? 0 : (a + b - 1) / b; }

// long-interleaver payload symbols (excluding preamble), SX128x (bench-fitted, as verified on SX1280)
static inline int32_t mlinkLiSymbolsSx128x(int32_t sf, int32_t pl, int32_t d, bool explicitHeader, bool crc)
{
    return mlinkCeilDivI(8 * pl * d + (sf >= 7 ? 64 : 0) + (explicitHeader ? 20 * d : 0) + (crc ? 16 * d : 0), 4 * sf);
}

// long-interleaver payload symbols (excluding preamble), LR11xx / LR20xx, per SWDR001 (no LDRO)
static inline int32_t mlinkLiSymbolsLr(int32_t sf, int32_t pl, int32_t d, bool explicitHeader, bool crc)
{
    const int32_t fs = sf <= 6 ? 1 : 0;
    const int32_t total = pl + (crc ? 2 : 0);
    if (!explicitHeader)
    {
        const int32_t s = sf - 2 + 2 * fs;
        if (8 * total * d <= 7 * 4 * s)
            return mlinkCeilDivI(8 * total * d, 4 * s);
        return mlinkCeilDivI(32 * sf + 8 * total * d - 32 * s, 4 * sf);
    }
    int32_t hb = (4 * sf + 8 * fs - 28) & ~0x07;
    if (hb < 8 * total && hb > 8 * pl)
        hb = 8 * pl;
    int32_t bits = 8 * total - hb;
    if (bits < 0)
        bits = 0;
    return mlinkCeilDivI(bits * d + 32 * sf, 4 * sf);
}

struct MlinkLora
{
    MlinkChip chip;
    uint8_t sf;        // 5..12
    uint32_t bwHz;     // 500000, 812500, ...
    uint8_t cr;        // 1..4 => 4/5..4/8
    bool longInterleave;
    uint8_t preamble;
    bool explicitHeader;
    bool loraCrc;
};

static inline uint32_t mlinkCeilDiv(int32_t a, int32_t b) { return a <= 0 ? 0 : (uint32_t)((a + b - 1) / b); }

// payload symbols, excluding preamble
static inline uint32_t mlinkPayloadSymbols(const MlinkLora &c, uint16_t pl)
{
    const int32_t sf = c.sf;
    if (c.longInterleave)
    {
        static const uint8_t d[] = {0, 5, 6, 8, 8};
        if (c.chip == MlinkChip::LR11xx || c.chip == MlinkChip::LR20xx)
            return (uint32_t)mlinkLiSymbolsLr(sf, pl, d[c.cr], c.explicitHeader, c.loraCrc);
        return (uint32_t)mlinkLiSymbolsSx128x(sf, pl, d[c.cr], c.explicitHeader, c.loraCrc);
    }
    int32_t bits = 8 * pl + 16 * (c.loraCrc ? 1 : 0) - 4 * sf + 20 * (c.explicitHeader ? 1 : 0) + (sf >= 7 ? 8 : 0);
    return 8 + mlinkCeilDiv(bits, 4 * sf) * (c.cr + 4);
}

// time on air in microseconds
static inline uint32_t mlinkToaUs(const MlinkLora &c, uint16_t pl)
{
    const bool fine = (c.chip != MlinkChip::SX127x) && c.sf <= 6;
    const float tsUs = (float)(1u << c.sf) * 1e6f / (float)c.bwHz;
    const float sym = (float)c.preamble + (fine ? 6.25f : 4.25f) + (float)mlinkPayloadSymbols(c, pl);
    return (uint32_t)(sym * tsUs + 0.5f);
}

// largest payload that fits in budgetUs (0 if none)
static inline uint16_t mlinkMaxPayload(const MlinkLora &c, uint32_t budgetUs, uint16_t cap = 255)
{
    uint16_t lo = 0;
    for (uint16_t pl = 1; pl <= cap; pl++)
    {
        if (mlinkToaUs(c, pl) > budgetUs)
            break;
        lo = pl;
    }
    return lo;
}
