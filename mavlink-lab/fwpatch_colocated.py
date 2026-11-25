"""Bench: a co-located transmitter on the TX board's radio 2 that shares the link's channels, to measure how each LoRa
coding/interleaving option survives short bursts on real SX1280 silicon. All of it is behind MLINK_BENCH_BURST /
MLINK_BENCH_CR / MLINK_BENCH_PADUP build flags.

- COMMAND_LONG 31012 to component 68 (consumed by the TX like 31010/31011): param1 = burst length us (0 = off),
  param2 = % of uplinks that get a burst.
- Before each MLINK uplink the TX arms an esp_timer so a CW burst from radio 2 (same channel: both radios hop together)
  lands inside the uplink's payload (after preamble + sync, before the end). The link uses radio 1 only.
- MLINK_BENCH_CR=<SX1280 CR code> overrides the CR of every MLINK rate (0x01 4/5 .. 0x04 4/8, 0x05/0x06/0x07 LI).
- MLINK_BENCH_PADUP pads every uplink to the frame's allowed uplink length, so all test packets are the same size.
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# ---- endpoint: the command
rep('lib/MLINK/mlink.h', '''    volatile int8_t localLossCmd = -1;''', '''    volatile int8_t localLossCmd = -1;
    // bench: command 31012 param1 = co-located burst length us, param2 = % of uplinks; -1 = none pending
    volatile int32_t localBurstUs = -1;
    volatile int8_t localBurstPct = -1;''')
rep('lib/MLINK/mlink.cpp', '''            if (cmd == 31010 || cmd == 31011)
            {
                float p1;
                memcpy(&p1, f + 10, 4);
                if (cmd == 31010)
                    localRateCmd = (int16_t)p1;
                else
                    localLossCmd = (int8_t)(p1 < 0 ? 0 : p1 > 100 ? 100 : p1);
                return; // ours, not the FC's
            }''', '''            if (cmd == 31010 || cmd == 31011 || cmd == 31012)
            {
                float p1, p2;
                memcpy(&p1, f + 10, 4);
                memcpy(&p2, f + 14, 4);
                if (cmd == 31010)
                    localRateCmd = (int16_t)p1;
                else if (cmd == 31011)
                    localLossCmd = (int8_t)(p1 < 0 ? 0 : p1 > 100 ? 100 : p1);
                else
                {
                    localBurstPct = (int8_t)(p2 < 0 ? 0 : p2 > 100 ? 100 : p2);
                    localBurstUs = (int32_t)(p1 < 0 ? 0 : p1);
                }
                return; // ours, not the FC's
            }''')

# ---- driver: CW on/off for one radio
rep('lib/SX1280Driver/SX1280.h', '''    uint8_t lastPreamble = 12;''', '''    uint8_t lastPreamble = 12;
#if defined(MLINK_BENCH_BURST)
    void BenchCwOn(SX12XX_Radio_Number_t r);   // CW on r's current frequency, PA on (other radio untouched)
    void BenchCwOff(SX12XX_Radio_Number_t r);  // back to FS, r's PA off
#endif''')
rep('lib/SX1280Driver/SX1280.cpp', '''void SX1280Driver::startCWTest(uint32_t freq, SX12XX_Radio_Number_t radioNumber)
{''', '''#if defined(MLINK_BENCH_BURST)
void SX1280Driver::BenchCwOn(SX12XX_Radio_Number_t r)
{
    uint8_t buffer;
    RFAMP.TXenable(r);
    hal.WriteCommand(SX1280_RADIO_SET_TXCONTINUOUSWAVE, &buffer, 0, r);
}

void SX1280Driver::BenchCwOff(SX12XX_Radio_Number_t r)
{
    uint8_t buf = SX1280_MODE_FS;
    hal.WriteCommand(SX1280_RADIO_SET_FS, &buf, 0, r);
    if (r == SX12XX_Radio_2 && GPIO_PIN_TX_ENABLE_2 != UNDEF_PIN)
        digitalWrite(GPIO_PIN_TX_ENABLE_2, LOW);
}
#endif

void SX1280Driver::startCWTest(uint32_t freq, SX12XX_Radio_Number_t radioNumber)
{''')

# ---- glue: schedule the burst; padding
rep('lib/MLINK/mlink_elrs.h', '''bool MlinkInjectLoss();''', '''bool MlinkInjectLoss();
#if defined(MLINK_BENCH_BURST)
// TX bench: arm a co-located burst for the uplink of len bytes about to be sent (call right before TXnb)
void MlinkBenchBurstArm(uint8_t len);
uint32_t MlinkBenchBurstCount();
uint32_t MlinkBenchBurstUs();
#endif''')
rep('lib/MLINK/mlink_elrs.cpp', '''uint8_t MlinkInjectedLossPct() { return injLossPct; }''', '''uint8_t MlinkInjectedLossPct() { return injLossPct; }

#if defined(MLINK_BENCH_BURST)
#include "esp_timer.h"
#include "SX1280Driver.h"
extern SX1280Driver Radio;
// time from TXnb() to the first preamble symbol on the air (TX startup, measured ~300-450 us on the SuperP)
#ifndef MLINK_BENCH_TXSTART_US
#define MLINK_BENCH_TXSTART_US 350
#endif
static volatile uint32_t burstUs = 0, burstCount = 0;
static volatile uint8_t burstPct = 0;
static esp_timer_handle_t tOn = nullptr, tOff = nullptr;
static void burstOff(void *) { Radio.BenchCwOff(SX12XX_Radio_2); }
static void burstOn(void *)
{
    Radio.BenchCwOn(SX12XX_Radio_2);
    esp_timer_start_once(tOff, burstUs);
    burstCount++;
}
uint32_t MlinkBenchBurstCount() { return burstCount; }
uint32_t MlinkBenchBurstUs() { return burstUs; }
void MlinkBenchBurstArm(uint8_t len)
{
    if (mlinkEp && mlinkEp->localBurstPct >= 0)
    {
        burstUs = mlinkEp->localBurstUs;
        burstPct = mlinkEp->localBurstPct;
        mlinkEp->localBurstPct = -1;
    }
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
    const uint32_t toa = MlinkToaUs(len);
    if (toa <= preUs + burstUs + tsUs)
        return;
    const uint32_t span = toa - preUs - burstUs;
    injRng ^= injRng << 13; injRng ^= injRng >> 17; injRng ^= injRng << 5;
    const uint32_t start = MLINK_BENCH_TXSTART_US + preUs + (injRng % span);
    esp_timer_stop(tOn);
    esp_timer_start_once(tOn, start);
}
#endif''')
rep('lib/MLINK/mlink_elrs.cpp', '''    uint16_t len = mlinkEp->buildPacket(pkt, cur->upMaxFor[txCurGrant], millis(), gNext);''', '''    uint16_t len = mlinkEp->buildPacket(pkt, cur->upMaxFor[txCurGrant], millis(), gNext);
#if defined(MLINK_BENCH_PADUP)
    {
        // bench: every uplink as long as this frame allows (END chunk + zeros), so test packets are equal length
        const uint16_t padTo = cur->upMaxFor[txCurGrant];
        if (len < padTo)
        {
            memset(pkt + len - 2, 0, padTo - len + 2);
            len = padTo;
        }
    }
#endif''')

rep('lib/MLINK/mlink_elrs.cpp', '''    bool valid;
    uint8_t rateIdx, maxLen;''', '''    bool valid;
    uint8_t rateIdx, maxLen;
    uint8_t sf, preamble; // modulation, kept for bench timing
    uint32_t bwHz;''')
rep('lib/MLINK/mlink_elrs.cpp', '''    t->rateIdx = rateIdx;
    t->maxLen = len;''', '''    t->rateIdx = rateIdx;
    t->maxLen = len;
    t->sf = sf;
    t->preamble = preamble;
    t->bwHz = bwHz;''')

# ---- TX: link on radio 1 only, arm the burst
rep('src/tx_main.cpp', '''      Radio.TxLen = mlinkLen;
      Radio.TXnb(mlinkPkt, false, mlinkPkt, transmittingRadio);
      return;''', '''      Radio.TxLen = mlinkLen;
#if defined(MLINK_BENCH_BURST)
      transmittingRadio = SX12XX_Radio_1; // radio 2 is the co-located burst source
      MlinkBenchBurstArm(mlinkLen);
#endif
      Radio.TXnb(mlinkPkt, false, mlinkPkt, transmittingRadio);
      return;''')

# ---- rate table: CR override for the MLINK rows
for old_cr in ('SX1280_LORA_CR_4_8, 12, TLM_RATIO_1_2, 1,  20000', 'SX1280_LORA_CR_4_6, 12, TLM_RATIO_1_2, 1,  60000',
               'SX1280_LORA_CR_4_6, 12, TLM_RATIO_1_2, 1, 100000', 'SX1280_LORA_CR_4_6, 12, TLM_RATIO_1_2, 1, 150000'):
    cr, rest = old_cr.split(', 12,', 1)
    rep('src/common.cpp', old_cr, f'MLINK_CR({cr}), 12,{rest}')
rep('src/common.cpp', '''#include "common.h"
''', '''#include "common.h"
#if defined(MLINK_BENCH_CR)
#define MLINK_CR(x) (MLINK_BENCH_CR) // bench: one CR for every MLINK rate
#else
#define MLINK_CR(x) (x)
#endif
''')
