#include "common.h"
#if defined(MLINK_BENCH_CR)
#define MLINK_CR(x) (MLINK_BENCH_CR) // bench: one CR for every MLINK rate
#else
#define MLINK_CR(x) (x)
#endif
// ELRS LoRa CR codes, the same on SX1280, LR11xx and LR2021 (checked by static_asserts next to each table):
// 0x01..0x04 = 4/5..4/8, 0x05/0x06/0x07 = long interleaver 4/5, 4/6, 4/8
#ifndef MLINK_CR_FAST
#define MLINK_CR_FAST 0x03 // M20: 4/7
#endif
#ifndef MLINK_CR_SLOW
#define MLINK_CR_SLOW 0x07 // M60, M100, M150: LI 4/8
#endif
#if defined(MLINK)
#ifndef MLINK_GRACE_MS
#define MLINK_GRACE_MS 4000 // DisconnectTimeoutMs: the RX keeps hopping this long after the last packet (fades, shadowed turns)
#endif
// MLINK rung sensitivities, shared by every 2.4 GHz chip: ~3 dB above the mlsim model (as ELRS's own figures relate
// to it); auto-rate margins are against these. All-812.5 kHz ladder (SF5..SF9) keeps symbol times matching the old
// 406 kHz rungs while packing more bits/symbol and doubling CFO tolerance. Preamble stays 12 across all rungs.
#define MLINK_RFPERF_M12(i) \
   ,{(i),     -104, 11000, MLINK_GRACE_MS, 2500,  6, 5000, SNR_SCALE( 5), SNR_SCALE(10.5)}
#define MLINK_RFPERF_ROWS(i) \
   ,{(i) + 0, -107, 17418, MLINK_GRACE_MS, 2500,  6, 5000, SNR_SCALE( 4), SNR_SCALE(9.5)} \
   ,{(i) + 1, -110, 32000, MLINK_GRACE_MS, 2800,  6, 5000, SNR_SCALE( 3), SNR_SCALE(9.0)} \
   ,{(i) + 2, -112, 44780, MLINK_GRACE_MS, 3000,  6, 5000, SNR_SCALE( 2), SNR_SCALE(8.5)} \
   ,{(i) + 3, -115, 65000, MLINK_GRACE_MS, 4000, 10, 5000, SNR_SCALE( 0), SNR_SCALE(7.5)} \
   ,{(i) + 4, -117, 65000, MLINK_GRACE_MS, 4500, 10, 5000, SNR_SCALE(-2), SNR_SCALE(6.5)}
#endif
#include "OTA.h"

#if defined(RADIO_SX127X)

#include "SX127xDriver.h"
SX127xDriver Radio;

expresslrs_mod_settings_s ExpressLRS_AirRateConfig[RATE_MAX] = {
    {0, RadioBandMod::Combined::LORA_900, RATE_LORA_900_200HZ,     SX127x_BW_500_00_KHZ, SX127x_SF_6, SX127x_CR_4_7,  8, TLM_RATIO_1_64, 4,  5000, OTA4_PACKET_SIZE, 1},
    {1, RadioBandMod::Combined::LORA_900, RATE_LORA_900_100HZ_8CH, SX127x_BW_500_00_KHZ, SX127x_SF_6, SX127x_CR_4_8,  8, TLM_RATIO_1_32, 4, 10000, OTA8_PACKET_SIZE, 1},
    {2, RadioBandMod::Combined::LORA_900, RATE_LORA_900_100HZ,     SX127x_BW_500_00_KHZ, SX127x_SF_7, SX127x_CR_4_7,  8, TLM_RATIO_1_32, 4, 10000, OTA4_PACKET_SIZE, 1},
    {3, RadioBandMod::Combined::LORA_900, RATE_LORA_900_50HZ,      SX127x_BW_500_00_KHZ, SX127x_SF_8, SX127x_CR_4_7, 10, TLM_RATIO_1_16, 4, 20000, OTA4_PACKET_SIZE, 1},
    {4, RadioBandMod::Combined::LORA_900, RATE_LORA_900_25HZ,      SX127x_BW_500_00_KHZ, SX127x_SF_9, SX127x_CR_4_7, 10, TLM_RATIO_1_8,  2, 40000, OTA4_PACKET_SIZE, 1},
    {5, RadioBandMod::Combined::LORA_900, RATE_LORA_900_50HZ_DVDA, SX127x_BW_500_00_KHZ, SX127x_SF_6, SX127x_CR_4_7,  8, TLM_RATIO_1_64, 2,  5000, OTA4_PACKET_SIZE, 4}};

expresslrs_rf_pref_params_s ExpressLRS_AirRateRFperf[RATE_MAX] = {
    {0, -112,  4380, 3000, 2500, 600, 5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {1, -112,  6690, 3500, 2500, 600, 5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {2, -117,  8770, 3500, 2500, 600, 5000, SNR_SCALE( 1), SNR_SCALE(2.5)},
    {3, -120, 18560, 4000, 2500, 600, 5000, SNR_SCALE(-1), SNR_SCALE(1.5)},
    {4, -123, 29950, 6000, 4000, 600, 5000, SNR_SCALE(-3), SNR_SCALE(0.5)},
    {5, -112,  4380, 3000, 2500, 600, 5000, SNR_SCALE( 1), SNR_SCALE(3.0)}};
#endif

#if defined(RADIO_SX128X)

#include "SX1280Driver.h"
SX1280Driver Radio;

expresslrs_mod_settings_s ExpressLRS_AirRateConfig[RATE_MAX] = {
    {0, RadioBandMod::Combined::FLRC_2G4, RATE_FLRC_2G4_1000HZ,     SX1280_FLRC_BR_0_650_BW_0_6, SX1280_FLRC_BT_1, SX1280_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 1},
    {1, RadioBandMod::Combined::FLRC_2G4, RATE_FLRC_2G4_500HZ,      SX1280_FLRC_BR_0_650_BW_0_6, SX1280_FLRC_BT_1, SX1280_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  2000, OTA4_PACKET_SIZE, 1},
    {2, RadioBandMod::Combined::FLRC_2G4, RATE_FLRC_2G4_500HZ_DVDA, SX1280_FLRC_BR_0_650_BW_0_6, SX1280_FLRC_BT_1, SX1280_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 2},
    {3, RadioBandMod::Combined::FLRC_2G4, RATE_FLRC_2G4_250HZ_DVDA, SX1280_FLRC_BR_0_650_BW_0_6, SX1280_FLRC_BT_1, SX1280_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 4},
    {4, RadioBandMod::Combined::LORA_2G4, RATE_LORA_2G4_500HZ,      SX1280_LORA_BW_0800,         SX1280_LORA_SF5,  SX1280_LORA_CR_LI_4_6, 12, TLM_RATIO_1_128, 4,  2000, OTA4_PACKET_SIZE, 1},
    {5, RadioBandMod::Combined::LORA_2G4, RATE_LORA_2G4_333HZ_8CH,  SX1280_LORA_BW_0800,         SX1280_LORA_SF5,  SX1280_LORA_CR_LI_4_8, 12, TLM_RATIO_1_128, 4,  3003, OTA8_PACKET_SIZE, 1},
    {6, RadioBandMod::Combined::LORA_2G4, RATE_LORA_2G4_250HZ,      SX1280_LORA_BW_0800,         SX1280_LORA_SF6,  SX1280_LORA_CR_LI_4_8, 14, TLM_RATIO_1_64,  4,  4000, OTA4_PACKET_SIZE, 1},
    {7, RadioBandMod::Combined::LORA_2G4, RATE_LORA_2G4_150HZ,      SX1280_LORA_BW_0800,         SX1280_LORA_SF7,  SX1280_LORA_CR_LI_4_8, 12, TLM_RATIO_1_32,  4,  6666, OTA4_PACKET_SIZE, 1},
    {8, RadioBandMod::Combined::LORA_2G4, RATE_LORA_2G4_100HZ_8CH,  SX1280_LORA_BW_0800,         SX1280_LORA_SF7,  SX1280_LORA_CR_LI_4_8, 12, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1},
    {9, RadioBandMod::Combined::LORA_2G4, RATE_LORA_2G4_50HZ,       SX1280_LORA_BW_0800,         SX1280_LORA_SF8,  SX1280_LORA_CR_LI_4_8, 12, TLM_RATIO_1_16,  2, 20000, OTA4_PACKET_SIZE, 1}
#if defined(MLINK)
    // MLINK frame mode: interval = one frame (uplink + downlink, split per frame by the announced grant);
    // PayloadLength = max explicit-header length. The TLM ratio field is ignored by the frame-mode paths.
   // hop every frame: a disconnected RX waits on the sync channel, which the TX visits once per pass over all channels,
   // so acquisition time = channels x hop interval x frame (M20: 1.6 s instead of 6.4 s)
   ,{10, RadioBandMod::Combined::LORA_2G4, RATE_MLINK_2G4_M12,   SX1280_LORA_BW_1600, SX1280_LORA_SF5, MLINK_CR(MLINK_CR_FAST), 12, TLM_RATIO_1_2, 1,  12000, RXBuffSize, 1}
   ,{11, RadioBandMod::Combined::LORA_2G4, RATE_MLINK_2G4_M20,   SX1280_LORA_BW_0800, SX1280_LORA_SF5, MLINK_CR(MLINK_CR_FAST), 12, TLM_RATIO_1_2, 1,  20000, RXBuffSize, 1}
   ,{12, RadioBandMod::Combined::LORA_2G4, RATE_MLINK_2G4_M36,   SX1280_LORA_BW_0800, SX1280_LORA_SF6, MLINK_CR(MLINK_CR_SLOW), 12, TLM_RATIO_1_2, 1,  36000, RXBuffSize, 1}
   ,{13, RadioBandMod::Combined::LORA_2G4, RATE_MLINK_2G4_M60,   SX1280_LORA_BW_0800, SX1280_LORA_SF7, MLINK_CR(MLINK_CR_SLOW), 12, TLM_RATIO_1_2, 1,  60000, RXBuffSize, 1}
   ,{14, RadioBandMod::Combined::LORA_2G4, RATE_MLINK_2G4_M100,  SX1280_LORA_BW_0800, SX1280_LORA_SF8, MLINK_CR(MLINK_CR_SLOW), 12, TLM_RATIO_1_2, 1, 100000, RXBuffSize, 1}
   ,{15, RadioBandMod::Combined::LORA_2G4, RATE_MLINK_2G4_M150,  SX1280_LORA_BW_0800, SX1280_LORA_SF9, MLINK_CR(MLINK_CR_SLOW), 12, TLM_RATIO_1_2, 1, 150000, RXBuffSize, 1}
#endif
};

expresslrs_rf_pref_params_s ExpressLRS_AirRateRFperf[RATE_MAX] = {
    {0, -104,   389, 2500, 2500,  3, 5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {1, -104,   389, 2500, 2500,  3, 5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {2, -104,   389, 2500, 2500,  3, 5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {3, -104,   389, 2500, 2500,  3, 5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {4, -105,  1507, 2500, 2500,  3, 5000, SNR_SCALE( 5), SNR_SCALE(9.5)},
    {5, -105,  2374, 2500, 2500,  4, 5000, SNR_SCALE( 5), SNR_SCALE(9.5)},
    {6, -108,  3300, 3000, 2500,  6, 5000, SNR_SCALE( 3), SNR_SCALE(9.5)},
    {7, -112,  5871, 3500, 2500, 10, 5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {8, -112,  7605, 3500, 2500, 11, 5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {9, -115, 10798, 4000, 2500,  0, 5000, SNR_SCALE(-1), SNR_SCALE(6.5)}
#if defined(MLINK)
    MLINK_RFPERF_M12(10)
    MLINK_RFPERF_ROWS(11)
#endif
};

#if defined(MLINK)
static_assert(SX1280_LORA_CR_4_5 == 0x01 && SX1280_LORA_CR_4_6 == 0x02 && SX1280_LORA_CR_4_7 == 0x03 && SX1280_LORA_CR_LI_4_8 == 0x07, "MLINK CR codes");

MlinkLoraParams ICACHE_RAM_ATTR mlinkLoraParams(const expresslrs_mod_settings_s *m)
{
    // SX1280: SF in the high nibble (SX1280_LORA_SF5 = 0x50); BW register codes (datasheet table 14-47)
    const uint8_t bw = m->bw;
    const uint32_t hz = bw == SX1280_LORA_BW_1600 ? 1625000 : bw == SX1280_LORA_BW_0800 ? 812500
                      : bw == SX1280_LORA_BW_0400 ? 406250 : 203125;
    return MlinkLoraParams{(uint8_t)(m->sf >> 4), m->cr, hz};
}
#endif
#endif

#if defined(RADIO_LR1121)

#include "LR1121Driver.h"
LR1121Driver Radio;

expresslrs_mod_settings_s ExpressLRS_AirRateConfig[RATE_MAX] = {
    {0,  RadioBandMod::Combined::GFSK_900,  RATE_FSK_900_1000HZ_8CH,  LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA8_PACKET_SIZE, 1},
    {1,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_250HZ,      LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_4_8,     8, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_4_8,     8, TLM_RATIO_1_64,  4,  4000, OTA4_PACKET_SIZE, 1},
    {2,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_200HZ_8CH,  LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_4_7,     8, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_64,  4,  5000, OTA8_PACKET_SIZE, 1},
    {3,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_200HZ,      LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_7,     8, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_64,  4,  5000, OTA4_PACKET_SIZE, 1},
    {4,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_100HZ_8CH,  LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_8,     8, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_8,     8, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1},
    {5,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_100HZ,      LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_4_7,     8, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_32,  4, 10000, OTA4_PACKET_SIZE, 1},
    {6,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_50HZ,       LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF8,       LR11XX_RADIO_LORA_CR_4_7,    10, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF8,       LR11XX_RADIO_LORA_CR_4_7,    10, TLM_RATIO_1_16,  4, 20000, OTA4_PACKET_SIZE, 1},
    {7,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_25HZ,       LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF9,       LR11XX_RADIO_LORA_CR_4_7,    10, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF9,       LR11XX_RADIO_LORA_CR_4_7,    10, TLM_RATIO_1_8,   2, 40000, OTA4_PACKET_SIZE, 1},
    {8,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_50HZ_DVDA,  LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_7,     8, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_64,  2,  5000, OTA4_PACKET_SIZE, 4},
    {9,  RadioBandMod::Combined::GFSK_2G4,  RATE_FSK_2G4_1000HZ,      LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 1},
    {10, RadioBandMod::Combined::GFSK_2G4,  RATE_FSK_2G4_500HZ_DVDA,  LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 2},
    {11, RadioBandMod::Combined::GFSK_2G4,  RATE_FSK_2G4_250HZ_DVDA,  LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, LR11XX_RADIO_GFSK_BITRATE_300k, LR11XX_RADIO_GFSK_BW_467000, LR11XX_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 4},
    {12, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_500HZ,      LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_LI_4_6, 12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_LI_4_6, 12, TLM_RATIO_1_128, 4,  2000, OTA4_PACKET_SIZE, 1},
    {13, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_333HZ_8CH,  LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF5,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_128, 4,  3003, OTA8_PACKET_SIZE, 1},
    {14, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_250HZ,      LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_LI_4_8, 14, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_LI_4_8, 14, TLM_RATIO_1_64,  4,  4000, OTA4_PACKET_SIZE, 1},
    {15, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_150HZ,      LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_32,  4,  6666, OTA4_PACKET_SIZE, 1},
    {16, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_100HZ_8CH,  LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1},
    {17, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_50HZ,       LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF8,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF8,       LR11XX_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_16,  2, 20000, OTA4_PACKET_SIZE, 1},
    {18, RadioBandMod::Combined::LORA_DUAL, RATE_LORA_DUAL_150HZ,     LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_8,    12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_LI_4_6, 12, TLM_RATIO_1_32,  4,  6666, OTA4_PACKET_SIZE, 1},
    {19, RadioBandMod::Combined::LORA_DUAL, RATE_LORA_DUAL_100HZ_8CH, LR11XX_RADIO_LORA_BW_500,       LR11XX_RADIO_LORA_SF6,       LR11XX_RADIO_LORA_CR_4_8,    18, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       LR11XX_RADIO_LORA_CR_LI_4_8, 14, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1}
#if defined(MLINK)
    // MLINK ladder, same air format as the SX1280 rows 10-13 (see there). 2.4 GHz only: the second set repeats the first.
   ,{20, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M20,       LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF5,       MLINK_CR(MLINK_CR_FAST),     12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF5,       MLINK_CR(MLINK_CR_FAST),     12, TLM_RATIO_1_2,   1,  20000, RXBuffSize, 1}
   ,{21, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M36,       LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF6,       MLINK_CR(MLINK_CR_SLOW),     12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF6,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1,  36000, RXBuffSize, 1}
   ,{22, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M60,       LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       MLINK_CR(MLINK_CR_SLOW),     12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF7,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1,  60000, RXBuffSize, 1}
   ,{23, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M100,      LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF8,       MLINK_CR(MLINK_CR_SLOW),     12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF8,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1, 100000, RXBuffSize, 1}
   ,{24, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M150,      LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF9,       MLINK_CR(MLINK_CR_SLOW),     12, LR11XX_RADIO_LORA_BW_800,       LR11XX_RADIO_LORA_SF9,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1, 150000, RXBuffSize, 1}
#endif
};

expresslrs_rf_pref_params_s ExpressLRS_AirRateRFperf[RATE_MAX] = {
    {0,  -101,   658, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {1,  -111,  3216, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)}, // These SNR_SCALE values all need to be checked!
    {2,  -111,  4240, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {3,  -112,  4380, 3000, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {4,  -112,  6690, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {5,  -117,  8770, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(2.5)},
    {6,  -120, 18560, 4000, 2500, 600,  5000, SNR_SCALE(-1), SNR_SCALE(1.5)},
    {7,  -123, 29950, 6000, 4000, 600,  5000, SNR_SCALE(-3), SNR_SCALE(0.5)},
    {8,  -112,  4380, 3000, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {9,  -103,   690, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {10, -103,   690, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {11, -103,   690, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {12, -105,  1507, 2500, 2500,   3,  5000, SNR_SCALE( 5), SNR_SCALE(9.5)},
    {13, -105,  2374, 2500, 2500,   4,  5000, SNR_SCALE( 5), SNR_SCALE(9.5)},
    {14, -108,  3300, 3000, 2500,   6,  5000, SNR_SCALE( 3), SNR_SCALE(9.5)},
    {15, -112,  5871, 3500, 2500,  10,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {16, -112,  7605, 3500, 2500,  11,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {17, -115, 10798, 4000, 2500,   0,  5000, SNR_SCALE(-1), SNR_SCALE(6.5)},
    {18, -112,  5871, 3500, 2500,  10,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {19, -112,  7456, 3500, 2500,  11,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)}
#if defined(MLINK)
    MLINK_RFPERF_ROWS(20)
#endif
};

#if defined(MLINK)
static_assert(LR11XX_RADIO_LORA_CR_4_5 == 0x01 && LR11XX_RADIO_LORA_CR_4_6 == 0x02 && LR11XX_RADIO_LORA_CR_4_7 == 0x03 && LR11XX_RADIO_LORA_CR_LI_4_8 == 0x07, "MLINK CR codes");

MlinkLoraParams ICACHE_RAM_ATTR mlinkLoraParams(const expresslrs_mod_settings_s *m)
{
    // LR11xx: SF as is; bandwidths as SWDR001 lr11xx_radio_get_lora_bw_in_hz() gives them (2.4 GHz: 203/406/812 kHz)
    const uint8_t bw = m->bw;
    const uint32_t hz = bw == LR11XX_RADIO_LORA_BW_800 ? 812000 : bw == LR11XX_RADIO_LORA_BW_400 ? 406000
                      : bw == LR11XX_RADIO_LORA_BW_200 ? 203000 : bw == LR11XX_RADIO_LORA_BW_500 ? 500000 : 250000;
    return MlinkLoraParams{m->sf, m->cr, hz};
}
#endif
#endif

#if defined(RADIO_LR2021)

#include "LR2021Driver.h"
LR2021Driver Radio;

expresslrs_mod_settings_s ExpressLRS_AirRateConfig[RATE_MAX] = {
    {0,  RadioBandMod::Combined::GFSK_900,  RATE_FSK_900_1000HZ_8CH,  LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA8_PACKET_SIZE, 1},
    {1,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_250HZ,      LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_4_8,     8, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_4_8,     8, TLM_RATIO_1_64,  4,  4000, OTA4_PACKET_SIZE, 1},
    {2,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_200HZ_8CH,  LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_4_7,     8, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_64,  4,  5000, OTA8_PACKET_SIZE, 1},
    {3,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_200HZ,      LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_7,     8, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_64,  4,  5000, OTA4_PACKET_SIZE, 1},
    {4,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_100HZ_8CH,  LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_8,     8, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_8,     8, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1},
    {5,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_100HZ,      LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_4_7,     8, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_32,  4, 10000, OTA4_PACKET_SIZE, 1},
    {6,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_50HZ,       LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF8,       LR2021_RADIO_LORA_CR_4_7,    10, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF8,       LR2021_RADIO_LORA_CR_4_7,    10, TLM_RATIO_1_16,  4, 20000, OTA4_PACKET_SIZE, 1},
    {7,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_25HZ,       LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF9,       LR2021_RADIO_LORA_CR_4_7,    10, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF9,       LR2021_RADIO_LORA_CR_4_7,    10, TLM_RATIO_1_8,   2, 40000, OTA4_PACKET_SIZE, 1},
    {8,  RadioBandMod::Combined::LORA_900,  RATE_LORA_900_50HZ_DVDA,  LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_7,     8, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_7,     8, TLM_RATIO_1_64,  2,  5000, OTA4_PACKET_SIZE, 4},
    {9,  RadioBandMod::Combined::FLRC_2G4,  RATE_FLRC_2G4_1000HZ,     LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 1},
    {10, RadioBandMod::Combined::FLRC_2G4,  RATE_FLRC_2G4_500HZ,      LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  2000, OTA4_PACKET_SIZE, 1},
    {11, RadioBandMod::Combined::FLRC_2G4,  RATE_FLRC_2G4_500HZ_DVDA, LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 2},
    {12, RadioBandMod::Combined::FLRC_2G4,  RATE_FLRC_2G4_250HZ_DVDA, LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, LR2021_RADIO_FLRC_BR_0_650_BW_0_6, LR2021_RADIO_FLRC_BT_1,      LR2021_RADIO_FLRC_CR_1_2,    32, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 4},
    {13, RadioBandMod::Combined::GFSK_2G4,  RATE_FSK_2G4_1000HZ,      LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 1},
    {14, RadioBandMod::Combined::GFSK_2G4,  RATE_FSK_2G4_500HZ_DVDA,  LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 2},
    {15, RadioBandMod::Combined::GFSK_2G4,  RATE_FSK_2G4_250HZ_DVDA,  LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, LR2021_RADIO_GFSK_BITRATE_300k, LR2021_RADIO_GFSK_BW_476000, LR2021_RADIO_GFSK_FDEV_100k, 16, TLM_RATIO_1_128, 2,  1000, OTA4_PACKET_SIZE, 4},
    {16, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_500HZ,      LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_LI_4_6, 12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_LI_4_6, 12, TLM_RATIO_1_128, 4,  2000, OTA4_PACKET_SIZE, 1},
    {17, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_333HZ_8CH,  LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_LI_4_8, 12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF5,       LR2021_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_128, 4,  3003, OTA8_PACKET_SIZE, 1},
    {18, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_250HZ,      LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_LI_4_8, 14, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_LI_4_8, 14, TLM_RATIO_1_64,  4,  4000, OTA4_PACKET_SIZE, 1},
    {19, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_150HZ,      LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_LI_4_8, 12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_32,  4,  6666, OTA4_PACKET_SIZE, 1},
    {20, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_100HZ_8CH,  LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_LI_4_8, 12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1},
    {21, RadioBandMod::Combined::LORA_2G4,  RATE_LORA_2G4_50HZ,       LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF8,       LR2021_RADIO_LORA_CR_LI_4_8, 12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF8,       LR2021_RADIO_LORA_CR_LI_4_8, 12, TLM_RATIO_1_16,  2, 20000, OTA4_PACKET_SIZE, 1},
    {22, RadioBandMod::Combined::LORA_DUAL, RATE_LORA_DUAL_150HZ,     LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_8,    12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_LI_4_6, 12, TLM_RATIO_1_32,  4,  6666, OTA4_PACKET_SIZE, 1},
    {23, RadioBandMod::Combined::LORA_DUAL, RATE_LORA_DUAL_100HZ_8CH, LR2021_RADIO_LORA_BW_500,       LR2021_RADIO_LORA_SF6,       LR2021_RADIO_LORA_CR_4_8,    18, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       LR2021_RADIO_LORA_CR_LI_4_8, 14, TLM_RATIO_1_32,  4, 10000, OTA8_PACKET_SIZE, 1}
#if defined(MLINK)
    // MLINK ladder, same air format as the SX1280 rows 10-13 (see there). 2.4 GHz only: the second set repeats the first.
   ,{24, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M20,       LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF5,       MLINK_CR(MLINK_CR_FAST),     12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF5,       MLINK_CR(MLINK_CR_FAST),     12, TLM_RATIO_1_2,   1,  20000, RXBuffSize, 1}
   ,{25, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M36,       LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF6,       MLINK_CR(MLINK_CR_SLOW),     12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF6,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1,  36000, RXBuffSize, 1}
   ,{26, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M60,       LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       MLINK_CR(MLINK_CR_SLOW),     12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF7,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1,  60000, RXBuffSize, 1}
   ,{27, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M100,      LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF8,       MLINK_CR(MLINK_CR_SLOW),     12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF8,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1, 100000, RXBuffSize, 1}
   ,{28, RadioBandMod::Combined::LORA_2G4,  RATE_MLINK_2G4_M150,      LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF9,       MLINK_CR(MLINK_CR_SLOW),     12, LR2021_RADIO_LORA_BW_800,       LR2021_RADIO_LORA_SF9,       MLINK_CR(MLINK_CR_SLOW),     12, TLM_RATIO_1_2,   1, 150000, RXBuffSize, 1}
#endif
};

expresslrs_rf_pref_params_s ExpressLRS_AirRateRFperf[RATE_MAX] = {
    {0,  -101,   658, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {1,  -111,  3216, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)}, // These SNR_SCALE values all need to be checked!
    {2,  -111,  4240, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {3,  -112,  4380, 3000, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {4,  -112,  6690, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {5,  -117,  8770, 3500, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(2.5)},
    {6,  -120, 18560, 4000, 2500, 600,  5000, SNR_SCALE(-1), SNR_SCALE(1.5)},
    {7,  -123, 29950, 6000, 4000, 600,  5000, SNR_SCALE(-3), SNR_SCALE(0.5)},
    {8,  -112,  4380, 3000, 2500, 600,  5000, SNR_SCALE( 1), SNR_SCALE(3.0)},
    {9,  -104,   389, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {10, -104,   389, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {11, -104,   389, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {12, -104,   389, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {13, -103,   690, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {14, -103,   690, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {15, -103,   690, 2500, 2500,   3,  5000, DYNPOWER_SNR_THRESH_NONE, DYNPOWER_SNR_THRESH_NONE},
    {16, -105,  1507, 2500, 2500,   3,  5000, SNR_SCALE( 5), SNR_SCALE(9.5)},
    {17, -105,  2374, 2500, 2500,   4,  5000, SNR_SCALE( 5), SNR_SCALE(9.5)},
    {18, -108,  3300, 3000, 2500,   6,  5000, SNR_SCALE( 3), SNR_SCALE(9.5)},
    {19, -112,  5871, 3500, 2500,  10,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {20, -112,  7605, 3500, 2500,  11,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {21, -115, 10798, 4000, 2500,   0,  5000, SNR_SCALE(-1), SNR_SCALE(6.5)},
    {22, -112,  5871, 3500, 2500,  10,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)},
    {23, -112,  7456, 3500, 2500,  11,  5000, SNR_SCALE( 0), SNR_SCALE(8.5)}
#if defined(MLINK)
    MLINK_RFPERF_ROWS(24)
#endif
};

#if defined(MLINK)
static_assert(LR2021_RADIO_LORA_CR_4_5 == 0x01 && LR2021_RADIO_LORA_CR_4_6 == 0x02 && LR2021_RADIO_LORA_CR_4_7 == 0x03 && LR2021_RADIO_LORA_CR_LI_4_8 == 0x07, "MLINK CR codes");

MlinkLoraParams ICACHE_RAM_ATTR mlinkLoraParams(const expresslrs_mod_settings_s *m)
{
    // LR2021: SF as is (the driver packs SF<<4 | BW into one byte). BW codes and Hz per the LR20xx datasheet rev 2.1,
    // table 9-3: 0x0F = 812.5 kHz, 0x0E = 406.25 kHz (ELRS's enum lacked it; added for MLINK), 0x06 = 500 kHz
    const uint8_t bw = m->bw;
    const uint32_t hz = bw == LR2021_RADIO_LORA_BW_800 ? 812500 : bw == LR2021_RADIO_LORA_BW_400 ? 406250
                      : bw == LR2021_RADIO_LORA_BW_500 ? 500000 : 62500;
    return MlinkLoraParams{m->sf, m->cr, hz};
}
#endif
#endif

// IRAM: the MLINK seamless rate switch calls these from timer ISRs (flash cache is off during config commits)
expresslrs_mod_settings_s * ICACHE_RAM_ATTR get_elrs_airRateConfig(uint8_t index)
{
    if (RATE_MAX <= index)
    {
        // Set to last usable entry in the array
        index = RATE_MAX - 1;
    }
    return &ExpressLRS_AirRateConfig[index];
}

expresslrs_rf_pref_params_s * ICACHE_RAM_ATTR get_elrs_RFperfParams(uint8_t index)
{
    if (RATE_MAX <= index)
    {
        // Set to last usable entry in the array
        index = RATE_MAX - 1;
    }
    return &ExpressLRS_AirRateRFperf[index];
}

#if defined(MLINK)
bool ICACHE_RAM_ATTR isMlinkRate(uint8_t index)
{
    if (index >= RATE_MAX)
        return false;
    const expresslrs_mod_settings_s *m = &ExpressLRS_AirRateConfig[index];
    return m->PayloadLength > 13 && RadioBandMod::isB2G4(m->radio_type) && !RadioBandMod::isFLRC(m->radio_type);
}

uint8_t ICACHE_RAM_ATTR mlinkRendezvousRate()
{
    uint8_t best = 0xFF;
    for (uint8_t i = 0; i < RATE_MAX; i++)
        if (isMlinkRate(i) && (best == 0xFF || ExpressLRS_AirRateRFperf[i].RXsensitivity < ExpressLRS_AirRateRFperf[best].RXsensitivity))
            best = i;
    return best;
}
#endif

uint8_t get_elrs_HandsetRate_max(uint8_t rateIndex, uint32_t minInterval)
{
    while (rateIndex < RATE_MAX)
    {
        expresslrs_mod_settings_s const * const ModParams = &ExpressLRS_AirRateConfig[rateIndex];
        // Handset interval = time between packets from handset, which is expected to be air rate * number of times it is sent
        uint32_t handsetInterval = ModParams->interval * ModParams->numOfSends;
        // never an MLINK rung: those are only reached through the MAVLink link mode
        if (handsetInterval >= minInterval && isSupportedRFRate(rateIndex) && !isMlinkRate(rateIndex))
            break;
        ++rateIndex;
    }

    return rateIndex;
}

/***
 * @brief Find the RFrates_e in the active ModParams table, returning true and its index if found
 * @param eRate (in) expresslrs_RFrates_e of rate to find
 * @param idx (out) Index into ExpressLRS_AirRateConfig[] of the rate, not modified if not found
 * @return true if rate is in the ModParams table, false if not
 */
bool ICACHE_RAM_ATTR enumRatetoIndex(expresslrs_RFrates_e const eRate, uint8_t &idx)
{
    for (uint8_t i = 0; i < RATE_MAX; i++)
    {
        expresslrs_mod_settings_s const *ModParams = &ExpressLRS_AirRateConfig[i];
        if (ModParams->enum_rate == eRate)
        {
            idx = i;
            return true;
        }
    }

    return false;
}

/***
 * @brief Find the RFrates_e in the active ModParams table, always returning a valid value
 * @param eRate (in) expresslrs_RFrates_e of rate to find
 * @return  A valid index into the ModParams table, even if the rate was not found
 */
uint8_t enumRatetoIndexSafe(expresslrs_RFrates_e const eRate)
{
    uint8_t idx;
    if (enumRatetoIndex(eRate, idx))
        return idx;

    // If 25Hz selected and not available, return the slowest rate available
    // else return the fastest rate available (500Hz selected but not available)
    return (eRate == RATE_LORA_900_25HZ) ? RATE_MAX - 1 : 0;
}

// Connection state information
bool connectionHasModelMatch = false;
bool teamraceHasModelMatch = true; // true if isTx or teamrace disabled or (enabled and channel in correct position)
bool InBindingMode = false;
uint8_t ExpressLRS_currTlmDenom = 1;
connectionState_e connectionState = disconnected;
expresslrs_mod_settings_s *ExpressLRS_currAirRate_Modparams = nullptr;
expresslrs_rf_pref_params_s *ExpressLRS_currAirRate_RFperfParams = nullptr;

// Current state of channels, CRSF format
uint32_t ChannelData[CRSF_NUM_CHANNELS];

/***
 * @brief Reset all ChannelData to CRSF_CHANNEL_VALUE_UNSET
 */
void ChannelDataReset()
{
    for (auto &ch : ChannelData)
        ch = CRSF_CHANNEL_VALUE_UNSET;
}

uint8_t ICACHE_RAM_ATTR TLMratioEnumToValue(expresslrs_tlm_ratio_e const enumval)
{
    // !! TLM_RATIO_STD/TLM_RATIO_DISARMED should be converted by the caller !!
    if (enumval == TLM_RATIO_NO_TLM)
        return 1;

    // 1 << (8 - (enumval - TLM_RATIO_NO_TLM))
    // 1_128 = 128, 1_64 = 64, 1_32 = 32, etc
    return 1 << (8 + TLM_RATIO_NO_TLM - enumval);
}

/***
 * @brief: Calculate number of 'burst' telemetry frames for the specified air rate and tlm ratio
 *
 * When attempting to send a LinkStats telemetry frame at most every TELEM_MIN_LINK_INTERVAL_MS,
 * calculate the number of sequential advanced telemetry frames before another LinkStats is due.
 ****/
uint8_t TLMBurstMaxForRateRatio(uint16_t const rateHz, uint8_t const ratioDiv)
{
    // Maximum ms between LINK_STATISTICS packets for determining burst max
    constexpr uint32_t TELEM_MIN_LINK_INTERVAL_MS = 512U;

    // telemInterval = 1000 / (hz / ratiodiv);
    // burst = TELEM_MIN_LINK_INTERVAL_MS / telemInterval;
    // This ^^^ rearranged to preserve precision vvv, using u32 because F1000 1:2 = 256
    unsigned retVal = TELEM_MIN_LINK_INTERVAL_MS * rateHz / ratioDiv / 1000U;

    // Reserve one slot for LINK telemetry. 256 becomes 255 here, safe for return in uint8_t
    if (retVal > 1)
        --retVal;
    else
        retVal = 1;
    //DBGLN("TLMburst: %d", retVal);

    return retVal;
}

bool ICACHE_RAM_ATTR isDualRadio()
{
    return GPIO_PIN_NSS_2 != UNDEF_PIN;
}


#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
/***
 * @brief Return true if the rate index passed is valid for the current RF hardware
 * @param index Index into the ModParams table
 */
bool ICACHE_RAM_ATTR isSupportedRFRate(uint8_t index)
{
    const expresslrs_mod_settings_s *const ModParams = get_elrs_airRateConfig(index);

    // Dual Band modes not supported for hardware with only a single LR1121
    if (!isDualRadio() && RadioBandMod::isBDUAL(ModParams->radio_type))
    {
        return false;
    }
    // 900MHz and Dual Band modes not supported for hardware with no 900MHz power values
    if (POWER_OUTPUT_VALUES_COUNT == 0 && !RadioBandMod::isB2G4(ModParams->radio_type))
    {
        return false;
    }
    // 2.4GHz and Dual Band modes not supported for hardware with no 2.4GHz power values
    if (POWER_OUTPUT_VALUES_DUAL_COUNT == 0 && !RadioBandMod::isB900(ModParams->radio_type))
    {
        return false;
    }
    return true;
}
#endif
