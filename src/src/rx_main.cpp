#include "CRSFRouter.h"
#include "LowPassFilter.h"
#include "rxtx_common.h"

#include "crc.h"
#include "stubborn_sender.h"
#include "stubborn_receiver.h"

#include "CRSFParameters.h"
#include "MeanAccumulator.h"
#include "PFD.h"
#include "dynpower.h"
#include "freqTable.h"
#include "msp.h"
#include "msptypes.h"
#include "options.h"

#include "rx-serial/SerialIO.h"
#include "rx-serial/SerialNOOP.h"
#include "rx-serial/SerialCRSF.h"
#include "rx-serial/SerialSBUS.h"
#include "rx-serial/SerialSUMD.h"
#include "rx-serial/SerialAirPort.h"
#include "rx-serial/SerialHoTT_TLM.h"
#include "rx-serial/SerialScorpion_TLM.h"
#include "rx-serial/SerialMavlink.h"
#if defined(MLINK)
#include "mlink_elrs.h"
#endif
#include "rx-serial/SerialTramp.h"
#include "rx-serial/SerialSmartAudio.h"
#include "rx-serial/SerialDisplayport.h"
#include "rx-serial/SerialGPS.h"

#include "devAnalogVbat.h"
#include "devBaro.h"
#include "devButton.h"
#include "devLED.h"
#include "devRXLUA.h"
#include "devServoOutput.h"
#include "devWIFI.h"
#include "RXEndpoint.h"
#include "RXOTAConnector.h"
#include "rx-serial/devSerialIO.h"

#include <LittleFS.h>
#if defined(PLATFORM_ESP8266)
#include <user_interface.h>
#elif defined(PLATFORM_ESP32)
#include "devSerialUpdate.h"
#include "devVTXSPI.h"
#include "devMSPVTX.h"
#include "devThermal.h"
#include "esp_task_wdt.h"
#endif

//
// Code encapsulated by the ARDUINO_CORE_INVERT_FIX #ifdef temporarily fixes EpressLRS issue #2609 which is caused
// by the Arduino core (see https://github.com/espressif/arduino-esp32/issues/9896) and fixed
// by Espressif with Arduino core release 3.0.3 (see https://github.com/espressif/arduino-esp32/pull/9950)
//
// With availability of Arduino core 3.0.3 and upgrading ExpressLRS to Arduino core 3.0.3 the temporary fix
// should be deleted again
//
// ARDUINO_CORE_INVERT_FIX PT1
#define ARDUINO_CORE_INVERT_FIX

#if defined(PLATFORM_ESP32) && defined(ARDUINO_CORE_INVERT_FIX)
#include "driver/uart.h"
#endif
// ARDUINO_CORE_INVERT_FIX PT1 end

//// CONSTANTS ////
#define SEND_LINK_STATS_TO_FC_INTERVAL 100
#define DIVERSITY_ANTENNA_INTERVAL 5
#define DIVERSITY_ANTENNA_RSSI_TRIGGER 5
#define PACKET_TO_TOCK_SLACK 200 // Desired buffer time between Packet ISR and Tock ISR
///////////////////

device_affinity_t ui_devices[] = {
  {&Serial0_device, 1},
#if defined(PLATFORM_ESP32)
  {&Serial1_device, 1},
  {&SerialUpdate_device, 1},
#endif
  {&LED_device, 0},
  {&RXLUA_device, 0},
  {&RGB_device, 0},
  {&WIFI_device, 0},
  {&Button_device, 0},
  {&AnalogVbat_device, 0},
  {&ServoOut_device, 1},
  {&Baro_device, 0}, // must come after AnalogVbat_device to slow updates
#if defined(PLATFORM_ESP32) && !defined(PLATFORM_ESP32_C3)
  {&VTxSPI_device, 0},
  {&MSPVTx_device, 0}, // dependency on VTxSPI_device
  {&Thermal_device, 0},
#endif
};

uint8_t antenna = 0;    // which antenna is currently in use
uint8_t geminiMode = 0;

PFD PFDloop;
Crc2Byte ota_crc;
ELRS_EEPROM eeprom;
RxConfig config;

CRSFRouter crsfRouter;
RXEndpoint crsfReceiver;
RXOTAConnector otaConnector;

bool crsfBatterySensorDetected = false;
bool crsfBaroSensorDetected = false;

extern bool webserverPreventAutoStart;
bool pwmSerialDefined = false;
uint32_t serialBaud;

/* SERIAL_PROTOCOL_TX is used by CRSF output */
#define SERIAL_PROTOCOL_TX Serial

#if defined(PLATFORM_ESP32)
    #define SERIAL1_PROTOCOL_TX Serial1

    // SBUS driver needs to distinguish stream for SBUS/DJI protocol
    const Stream *serial_protocol_tx = &(SERIAL_PROTOCOL_TX);
    const Stream *serial1_protocol_tx = &(SERIAL1_PROTOCOL_TX);

    SerialIO *serial1IO = nullptr;
#endif

SerialIO *serialIO = nullptr;
// serialIO when it is a SerialMavlink, else nullptr. The TX can switch the protocol to MAVLink on a
// receiver with no serial port (serialIO is then a SerialNOOP), so casting serialIO is not safe
static SerialMavlink *serialMavlink = nullptr;

#define SERIAL_PROTOCOL_RX Serial
#define SERIAL1_PROTOCOL_RX Serial1

StubbornSender DataDlSender;
uint8_t DataDlBuffer[CRSF_MAX_PACKET_LEN];
static uint8_t telemetryBurstCount;
static uint8_t telemetryBurstMax;

StubbornReceiver DataUlReceiver;
uint8_t DataUlBuffer[ELRS_DATA_UL_BUFFER];

static uint8_t NextTelemetryType = PACKET_TYPE_LINKSTATS;
static bool telemBurstValid;
/// PFD Filters ////////////////
LPF LPF_Offset(2);
LPF LPF_OffsetDx(4);

/// LQ/RSSI/SNR Calculation //////////
LQCALC<100> LQCalc;
LQCALC<100> LQCalcDVDA;
uint8_t uplinkLQ;
LPF LPF_UplinkRSSI0(5);  // track rssi per antenna
LPF LPF_UplinkRSSI1(5);
MeanAccumulator<int32_t, int8_t, -16> SnrMean;

static uint8_t scanIndex;
uint8_t ExpressLRS_nextAirRateIndex;
int8_t SwitchModePending;

int32_t PfdPrevRawOffset;
RXtimerState_e RXtimerState;
uint32_t GotConnectionMillis = 0;
const uint32_t ConsiderConnGoodMillis = 1000; // minimum time before we can consider a connection to be 'good'
bool doStartTimer = false;

///////////////////////////////////////////////

static bool alreadyTLMresp = false;

//////////////////////////////////////////////////////////////

///////Variables for Telemetry and Link Quality///////////////
uint32_t LastValidPacket = 0;           //Time the last valid packet was recv
uint32_t LastSyncPacket = 0;            //Time the last valid packet was recv

static uint32_t SendLinkStatstoFCintervalLastSent;

int16_t RFnoiseFloor; //measurement of the current RF noise floor
#if defined(DEBUG_RX_SCOREBOARD)
static bool lastPacketCrcError;
#endif
///////////////////////////////////////////////////////////////

/// Variables for Sync Behaviour ////
uint32_t cycleInterval; // in ms
uint32_t RFmodeLastCycled = 0;
#define RFmodeCycleMultiplierSlow 10
uint8_t RFmodeCycleMultiplier;
bool LockRFmode = false;
///////////////////////////////////////

#if defined(DEBUG_BF_LINK_STATS)
// Debug vars
uint8_t debug1 = 0;
uint8_t debug2 = 0;
uint8_t debug3 = 0;
int8_t debug4 = 0;
///////////////////////////////////////
#endif

#if defined(DEBUG_RCVR_LINKSTATS)
static bool debugRcvrLinkstatsPending;
static uint8_t debugRcvrLinkstatsFhssIdx;
#endif

bool BindingModeRequest = false;

extern void setWifiUpdateMode();
void reconfigureSerial();

uint8_t getLq()
{
    return LQCalc.getLQ();
}

bool getGpsTelemetry(gps_telemetry_t &out)
{
    return SerialGPS::getTelemetryInfo(out);
}

static inline void checkGeminiMode()
{
    if (isDualRadio())
    {
#if defined(MLINK)
        if (OtaIsMlink)
        {
            // MLINK: the TX's multi-radio mode decides (announced in every uplink), not our antenna setting
            geminiMode = MlinkMrMode() != MLINK_MR_OFF;
            return;
        }
#endif
        geminiMode = config.GetAntennaMode() || FHSSuseDualBand; // Force Gemini when in DualBand mode.  Whats the point of using a single frequency!
    }
}

static uint8_t minLqForChaos()
{
    // Determine the most number of CRC-passing packets we could receive on
    // a single channel out of 100 packets that fill the LQcalc span.
    // The LQ must be GREATER THAN this value, not >=
    // The amount of time we coexist on the same channel is
    // 100 divided by the total number of packets in a FHSS loop (rounded up)
    // and there would be 4x packets received each time it passes by so
    // FHSShopInterval * ceil(100 / FHSShopInterval * numfhss) or
    // FHSShopInterval * trunc((100 + (FHSShopInterval * numfhss) - 1) / (FHSShopInterval * numfhss))
    // With a interval of 4 this works out to: 2.4=4, FCC915=4, AU915=8, EU868=8, EU/AU433=36
    const uint32_t numfhss = FHSSgetChannelCount();
    const uint8_t interval = ExpressLRS_currAirRate_Modparams->FHSShopInterval;
    return interval * ((interval * numfhss + 99) / (interval * numfhss));
}

void ICACHE_RAM_ATTR getRFlinkInfo()
{
    int32_t rssiDBM = Radio.LastPacketRSSI;

    if (GPIO_PIN_NSS_2 != UNDEF_PIN)
    {
        int32_t rssiDBM2 = Radio.LastPacketRSSI2;

        #if !defined(DEBUG_RCVR_LINKSTATS)
        rssiDBM = LPF_UplinkRSSI0.update(rssiDBM);
        rssiDBM2 = LPF_UplinkRSSI1.update(rssiDBM2);
        #endif
        rssiDBM = (rssiDBM > 0) ? 0 : rssiDBM;
        rssiDBM2 = (rssiDBM2 > 0) ? 0 : rssiDBM2;

        // BetaFlight/iNav expect positive values for -dBm (e.g. -80dBm -> sent as 80)
        linkStats.uplink_RSSI_1 = -rssiDBM;
        linkStats.uplink_RSSI_2 = -rssiDBM2;
        antenna = (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1) ? 0 : 1;
    }
    else if (antenna == 0)
    {
        #if !defined(DEBUG_RCVR_LINKSTATS)
        rssiDBM = LPF_UplinkRSSI0.update(rssiDBM);
        #endif
        if (rssiDBM > 0) rssiDBM = 0;
        // BetaFlight/iNav expect positive values for -dBm (e.g. -80dBm -> sent as 80)
        linkStats.uplink_RSSI_1 = -rssiDBM;
    }
    else
    {
        #if !defined(DEBUG_RCVR_LINKSTATS)
        rssiDBM = LPF_UplinkRSSI1.update(rssiDBM);
        #endif
        if (rssiDBM > 0) rssiDBM = 0;
        // BetaFlight/iNav expect positive values for -dBm (e.g. -80dBm -> sent as 80)
        // May be overwritten below if DEBUG_BF_LINK_STATS is set
        linkStats.uplink_RSSI_2 = -rssiDBM;
    }

    SnrMean.add(Radio.LastPacketSNRRaw);

    linkStats.active_antenna = antenna;
    linkStats.uplink_SNR = SNR_DESCALE(Radio.LastPacketSNRRaw); // possibly overriden below
    //linkStats.uplink_Link_quality = uplinkLQ; // handled in Tick
    linkStats.rf_Mode = ExpressLRS_currAirRate_Modparams->enum_rate;
    //DBGLN(linkStats.uplink_RSSI_1);
    #if defined(DEBUG_BF_LINK_STATS)
    linkStats.downlink_RSSI_1 = debug1;
    linkStats.downlink_Link_quality = debug2;
    linkStats.downlink_SNR = debug3;
    linkStats.uplink_RSSI_2 = debug4;
    #endif

    #if defined(DEBUG_RCVR_LINKSTATS)
    // DEBUG_RCVR_LINKSTATS gets full precision SNR, override the value
    linkStats.uplink_SNR = Radio.LastPacketSNRRaw;
    debugRcvrLinkstatsFhssIdx = FHSSusePrimaryFreqBand ? FHSSsequence[FHSSptr] : FHSSsequence_DualBand[FHSSptr];
    #endif
}

#if defined(BENCH_STATS)
// the radio's own TX counters (txCalls, txTo, fromRx, fromFs, fromStby): only the SX1280 driver keeps them
#if defined(RADIO_SX128X)
#define BENCH_RADIO_TX_COUNTERS (unsigned)Radio.benchTxCalls, (unsigned)Radio.benchTxTimeout, \
    (unsigned)Radio.benchTxFromMode[SX1280_MODE_RX_CONT], (unsigned)Radio.benchTxFromMode[SX1280_MODE_FS], \
    (unsigned)Radio.benchTxFromMode[SX1280_MODE_STDBY_RC]
#else
#define BENCH_RADIO_TX_COUNTERS 0u, 0u, 0u, 0u, 0u
#endif
volatile uint32_t benchLost[10], benchLostLast;
#define BENCH_LOST(n) do { benchLost[n]++; benchLostLast = n; } while (0)
#else
#define BENCH_LOST(n) do {} while (0)
#endif
#if defined(MLINK)
// tables for every MLINK rate (task context), then select this one. mlinkLoraParams() decodes the chip's rate row.
static void mlinkPrepareAll(const expresslrs_mod_settings_s *ModParams)
{
    for (uint8_t i = 0; i < RATE_MAX; i++)
        if (isMlinkRate(i))
        {
            const expresslrs_mod_settings_s *m = get_elrs_airRateConfig(i);
            const MlinkLoraParams p = mlinkLoraParams(m);
            MlinkPrepareRate(i, m->enum_rate, p.sf, p.cr, m->PreambleLen, m->PayloadLength, m->interval, p.bwHz);
        }
    const MlinkLoraParams p = mlinkLoraParams(ModParams);
    MlinkSetAirParams(ModParams->index, ModParams->enum_rate, p.sf, p.cr, ModParams->PreambleLen, ModParams->PayloadLength,
                      ModParams->interval, p.bwHz);
}

// seamless switch: radio modulation + rate pointers, nothing else (FHSS, nonce, PFD, connection state survive)
static void ICACHE_RAM_ATTR mlinkApplyRadioRate(uint8_t idx)
{
    expresslrs_mod_settings_s *const m = get_elrs_airRateConfig(idx);
    Radio.ReconfigLoRaMlink(m->bw, m->sf, m->cr, m->PreambleLen, m->PayloadLength);
    ExpressLRS_currAirRate_Modparams = m;
    ExpressLRS_currAirRate_RFperfParams = get_elrs_RFperfParams(idx);
    linkStats.rf_Mode = m->enum_rate;
}
#endif
#if defined(MLINK)
static volatile int16_t mlinkRadioSwitchPending = -1; // RX: rate to put the radio on at the next tock
static volatile uint8_t mlinkFastPull = 0;            // RX: snap PFD directly for first few frames after a rate switch
// odd while the tock is moving the current and next rate together: the loop's forced-change test must not see the
// two halves of a seamless switch and take it for a rate change
static volatile uint32_t mlinkSwitchSeq = 0;
#endif

void SetRFLinkRate(uint8_t index, bool bindMode) // Set speed of RF link
{
    expresslrs_mod_settings_s *const ModParams = get_elrs_airRateConfig(index);
    expresslrs_rf_pref_params_s *const RFperf = get_elrs_RFperfParams(index);

    // Binding always uses invertIQ
    bool invertIQ = bindMode || (UID[5] & 0x01);

    uint32_t interval = ModParams->interval;
#if defined(DEBUG_FREQ_CORRECTION) && defined(RADIO_SX128X)
    interval = interval * 12 / 10; // increase the packet interval by 20% to allow adding packet header
#endif

    hwTimer::updateInterval(interval);

#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
    FHSSusePrimaryFreqBand = !RadioBandMod::isB2G4(ModParams->radio_type);
    FHSSuseDualBand = RadioBandMod::isBDUAL(ModParams->radio_type);
#endif

    Radio.Config(ModParams->bw, ModParams->sf, ModParams->cr, FHSSgetInitialFreq(),
                 ModParams->PreambleLen, invertIQ, ModParams->PayloadLength
#if defined(RADIO_SX128X)
                 , OtaGetUidSeed(), OtaCrcInitializer, ModParams->radio_type
#elif defined(RADIO_LR1121)
                 , ModParams->radio_type, (uint8_t)UID[5], (uint8_t)UID[4]
#elif defined(RADIO_LR2021)
                 , ModParams->radio_type, (uint8_t)UID[5], (uint8_t)UID[4]
                 , OtaGetUidSeed(), OtaCrcInitializer
#endif
                 );

#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
    if (FHSSuseDualBand)
    {
        Radio.Config(ModParams->bw2, ModParams->sf2, ModParams->cr2, FHSSgetInitialGeminiFreq(),
                    ModParams->PreambleLen2, invertIQ, ModParams->PayloadLength,
                    ModParams->radio_type, (uint8_t)UID[5], (uint8_t)UID[4],
#if defined(RADIO_LR2021)
                    OtaGetUidSeed(), OtaCrcInitializer,
#endif
                    SX12XX_Radio_2);
    }
#endif

    Radio.FuzzySNRThreshold = (RFperf->DynpowerSnrThreshUp == DYNPOWER_SNR_THRESH_NONE) ? 0 : (RFperf->DynpowerSnrThreshDn - RFperf->DynpowerSnrThreshUp);

    checkGeminiMode();
    if (geminiMode)
    {
        Radio.SetFrequencyReg(FHSSgetInitialGeminiFreq(), SX12XX_Radio_2, false);
    }

#if defined(MLINK)
    if (isMlinkRate(index))
    {
        MlinkInit(false);
        MlinkMrInit(isDualRadio());
        mlinkPrepareAll(ModParams);
    }
#endif
    OtaUpdateSerializers(smWideOr8ch, ModParams->PayloadLength);
#if defined(MLINK)
    // frame mode places the tick (downlink) per frame; other rates keep it mid-interval
    hwTimer::setNextTickOffset(OtaIsMlink ? MlinkRxNextTickOffsetUs() : 0);
#endif
    DataUlReceiver.setMaxPackageIndex(ELRS_MSP_MAX_PACKAGES);
    DataDlSender.setMaxPackageIndex(OtaIsFullRes ? ELRS8_DATA_DL_MAX_PACKAGES : ELRS4_DATA_DL_MAX_PACKAGES);

    // Wait for (11/10) 110% of time it takes to cycle through all freqs in FHSS table (in ms)
    cycleInterval = ((uint32_t)11U * FHSSgetChannelCount() * ModParams->FHSShopInterval * interval) / (10U * 1000U);

    ExpressLRS_currAirRate_Modparams = ModParams;
    ExpressLRS_currAirRate_RFperfParams = RFperf;
    ExpressLRS_nextAirRateIndex = index; // presumably we just handled this
    telemBurstValid = false;

    LbtEnableIfRequired();
}

#if defined(MLINK)
// Gemini: HandleFHSS swaps which radio holds the primary vs the gemini frequency every hop (the TX keeps radio 1 on
// primary, radio 2 on gemini). The radio that received the last uplink is therefore only right for the downlink in
// that same frame: after a missed uplink it now sits on the other frequency, and the TX's radio for that frequency
// may not be listening (bench: the downlink after a missed uplink arrived 0-3 % of the time). Remember the
// frequency role instead, and map it to whichever radio holds it now.
static int8_t mlinkDlRole = -1; // 0 = primary frequency, 1 = gemini frequency, -1 = none yet
static SX12XX_Radio_Number_t ICACHE_RAM_ATTR mlinkPrimaryRadio()
{
    if (!geminiMode || FHSSuseDualBand || ((OtaNonce / ExpressLRS_currAirRate_Modparams->FHSShopInterval) % 2 == 0))
        return SX12XX_Radio_1;
    return SX12XX_Radio_2;
}
static void ICACHE_RAM_ATTR mlinkNoteRxRadio()
{
    if (geminiMode && isDualRadio())
        mlinkDlRole = Radio.GetStrongestReceivingRadio() == mlinkPrimaryRadio() ? 0 : 1;
}
static SX12XX_Radio_Number_t ICACHE_RAM_ATTR mlinkDownlinkRadio()
{
    if (!isDualRadio())
        return SX12XX_Radio_1;
    if (!geminiMode || mlinkDlRole < 0)
        return Radio.GetStrongestReceivingRadio();
    const SX12XX_Radio_Number_t p = mlinkPrimaryRadio();
    return mlinkDlRole == 0 ? p : (p == SX12XX_Radio_1 ? SX12XX_Radio_2 : SX12XX_Radio_1);
}
#endif

#if defined(MLINK)
static uint8_t mlinkSlotsGot = 0; // multi-radio speed: packet slots (A/B) received this frame

static inline uint32_t ICACHE_RAM_ATTR mlinkFreqReg(uint32_t reg)
{
#if defined(RADIO_SX128X)
    // Match TX: at 1625 kHz BW, remap channel 0 (2400.4 MHz) to 2480.4 MHz to stay inside 2400-2483.5 MHz.
    constexpr uint32_t minReg = FREQ_HZ_TO_REG_VAL(2400800000);
    constexpr uint32_t shiftReg = FREQ_HZ_TO_REG_VAL(2480400000) - FREQ_HZ_TO_REG_VAL(2400400000);
    if (OtaIsMlink && ExpressLRS_currAirRate_Modparams->bw == SX1280_LORA_BW_1600 && reg <= minReg)
        return reg + shiftReg;
#endif
    return reg;
}
#endif

static void ICACHE_RAM_ATTR HandleFHSS()
{
#if defined(MLINK)
    // MLINK: the TX's multi-radio mode (announced in every uplink) decides Gemini, not our antenna setting
    if (OtaIsMlink && isDualRadio())
    {
        geminiMode = MlinkMrMode() != MLINK_MR_OFF;
        Radio.KeepOtherRadioIrq = MlinkMrMode() == MLINK_MR_SPEED;
    }
    if (OtaIsMlink && !FHSSuseDualBand)
        FreqCorrection_2 = FreqCorrection; // the gemini frequency uses the same (shared) correction
#endif
    uint8_t modresultFHSS = OtaNonce % ExpressLRS_currAirRate_Modparams->FHSShopInterval;

    if ((ExpressLRS_currAirRate_Modparams->FHSShopInterval == 0) || InBindingMode || (modresultFHSS != 0) || (connectionState == disconnected))
    {
        return;
    }

    if (geminiMode)
    {
        if (((OtaNonce / ExpressLRS_currAirRate_Modparams->FHSShopInterval) % 2 == 0) || FHSSuseDualBand) // When in DualBand do not switch between radios.  The OTA modulation paramters and HighFreq/LowFreq Tx amps are set during Config.

        {
#if defined(MLINK)
            Radio.SetFrequencyReg(mlinkFreqReg(FHSSgetNextFreq()), SX12XX_Radio_1, false);
            Radio.SetFrequencyReg(mlinkFreqReg(FHSSgetGeminiFreq()), SX12XX_Radio_2, false);
#else
            Radio.SetFrequencyReg(FHSSgetNextFreq(), SX12XX_Radio_1, false);
            Radio.SetFrequencyReg(FHSSgetGeminiFreq(), SX12XX_Radio_2, false);
#endif
        }
        else
        {
            // Write radio1 first. This optimises the SPI traffic order.
#if defined(MLINK)
            uint32_t freqRadio2 = mlinkFreqReg(FHSSgetNextFreq());
            Radio.SetFrequencyReg(mlinkFreqReg(FHSSgetGeminiFreq()), SX12XX_Radio_1, false);
#else
            uint32_t freqRadio2 = FHSSgetNextFreq();
            Radio.SetFrequencyReg(FHSSgetGeminiFreq(), SX12XX_Radio_1, false);
#endif
            Radio.SetFrequencyReg(freqRadio2, SX12XX_Radio_2, false);
        }
    }
    else
    {
#if defined(MLINK)
        Radio.SetFrequencyReg(mlinkFreqReg(FHSSgetNextFreq()), SX12XX_Radio_All, false);
#else
        Radio.SetFrequencyReg(FHSSgetNextFreq(), SX12XX_Radio_All, false);
#endif
    }

#if defined(RADIO_SX127X)
    // SX127x radio has to reset receive mode after hopping
    uint8_t modresultTLM = OtaNonce % ExpressLRS_currTlmDenom;
    if (modresultTLM != 0 || ExpressLRS_currTlmDenom == 1) // if we are about to send a tlm response don't bother going back to rx
    {
        Radio.RXnb();
    }
#endif
    LbtCcaTimerStart();
}

void ICACHE_RAM_ATTR LinkStatsToOta(OTA_LinkStats_s * const ls)
{
    // The value in linkstatistics is "positivized" (inverted polarity)
    // and must be inverted on the TX side. Positive values are used
    // so save a bit to encode which antenna is in use
    ls->uplink_RSSI_1 = linkStats.uplink_RSSI_1;
    ls->uplink_RSSI_2 = linkStats.uplink_RSSI_2;
    ls->antenna = antenna;
    ls->modelMatch = connectionHasModelMatch;
    ls->lq = linkStats.uplink_Link_quality;
    ls->trueDiversityAvailable = isDualRadio();
#if defined(DEBUG_FREQ_CORRECTION)
    ls->SNR = FreqCorrection * 127 / FreqCorrectionMax;
#else
    if (SnrMean.getCount())
    {
        ls->SNR = SnrMean.mean();
    }
    else
    {
        ls->SNR = SnrMean.previousMean();
    }
#endif
}

#define GenerateOtaDataDl(ota, member, ls)  {\
   const size_t dataLen = sizeof(otaPkt.ota.member.payload); \
   otaPkt.ota.data_dl.stubbornAck = DataUlReceiver.GetCurrentConfirm(); \
   if (geminiMode) \
    { \
        sendGeminiBuffer = true; \
        WORD_ALIGNED_ATTR uint8_t geminiSpanBuffer[2 * dataLen] = {0}; \
\
        otaPkt.ota.data_dl.packageIndex = DataDlSender.GetCurrentPayload(geminiSpanBuffer, sizeof(geminiSpanBuffer)); \
        memcpy(otaPkt.ota.member.payload, geminiSpanBuffer, dataLen); \
        if (ls) LinkStatsToOta(ls); \
\
        otaPktGemini = otaPkt; \
        memcpy(otaPktGemini.ota.member.payload, &geminiSpanBuffer[dataLen], dataLen); \
    } \
    else \
    { \
        otaPkt.ota.data_dl.packageIndex = DataDlSender.GetCurrentPayload(otaPkt.ota.member.payload, dataLen); \
        if (ls) LinkStatsToOta(ls); \
    } \
}

bool ICACHE_RAM_ATTR HandleSendDataDl()
{
    uint8_t modresult = OtaNonce % ExpressLRS_currTlmDenom;

    if ((connectionState == disconnected) || (ExpressLRS_currTlmDenom == 1) || (alreadyTLMresp == true) || (modresult != 0) || !teamraceHasModelMatch)
    {
        return false; // don't bother sending tlm if disconnected or TLM is off
    }

    // ESP requires word aligned buffer
    WORD_ALIGNED_ATTR OTA_Packet_s otaPkt = {0};
    WORD_ALIGNED_ATTR OTA_Packet_s otaPktGemini = {0};
    alreadyTLMresp = true;
    bool sendGeminiBuffer = false;

    bool tlmQueued = false;
    if (firmwareOptions.is_airport)
    {
        tlmQueued = ((SerialAirPort *)serialIO)->isTlmQueued();
    }
    else
    {
        tlmQueued = DataDlSender.IsActive();
    }

    if (NextTelemetryType == PACKET_TYPE_LINKSTATS || !tlmQueued)
    {
        otaPkt.std.type = PACKET_TYPE_LINKSTATS;
        if (OtaIsFullRes)
        {
            GenerateOtaDataDl(full, data_dl.ul_link_stats,
                &otaPkt.full.data_dl.ul_link_stats.stats);
        }
        else
        {
            GenerateOtaDataDl(std, data_dl.ul_link_stats,
                &otaPkt.std.data_dl.ul_link_stats.stats);
        }

        NextTelemetryType = PACKET_TYPE_DATA;
        // Start the count at 1 because the next will be DATA and doing +1 before checking
        // against Max below is for some reason 10 bytes more code
        telemetryBurstCount = 1;
    }
    else // if tlmQueued
    {
        if (telemetryBurstCount < telemetryBurstMax)
        {
            telemetryBurstCount++;
        }
        else
        {
            NextTelemetryType = PACKET_TYPE_LINKSTATS;
        }

        otaPkt.std.type = PACKET_TYPE_DATA;
        if (firmwareOptions.is_airport)
        {
            OtaPackAirportData(&otaPkt, &((SerialAirPort *)serialIO)->apInputBuffer);
        }
        else if (OtaIsFullRes)
        {
            GenerateOtaDataDl(full, data_dl, nullptr);
        }
        else
        {
            GenerateOtaDataDl(std, data_dl, nullptr);
        }
    }

    OtaGeneratePacketCrc(&otaPkt);
    if (sendGeminiBuffer)
    {
        OtaGeneratePacketCrc(&otaPktGemini);
    }

    SX12XX_Radio_Number_t transmittingRadio;
    if (config.GetForceTlmOff())
    {
        transmittingRadio = SX12XX_Radio_NONE;
    }
    else
    {
        transmittingRadio = LbtChannelIsClear(SX12XX_Radio_All);   // weed out the radio(s) if channel in use
        if (isDualRadio() && !geminiMode && transmittingRadio == SX12XX_Radio_All) // If the receiver is in diversity mode, only send TLM on a single radio.
        {
            transmittingRadio = Radio.GetStrongestReceivingRadio(); // Pick the radio with best rf connection to the tx.
        }
    }

    // Gemini flips frequencies between radios on the rx side only.  This is to help minimise antenna cross polarization.
    // The payloads need to be switch when this happens.
    // GemX does not switch due to the time required to reconfigure the LR1121 params.
    if ((OtaNonce/ExpressLRS_currAirRate_Modparams->FHSShopInterval) % 2 == 0 || !sendGeminiBuffer || FHSSuseDualBand)
    {
        Radio.TXnb((uint8_t*)&otaPkt, sendGeminiBuffer, (uint8_t*)&otaPktGemini, transmittingRadio);
    }
    else
    {
        Radio.TXnb((uint8_t*)&otaPktGemini, sendGeminiBuffer, (uint8_t*)&otaPkt, transmittingRadio);
    }

    if (transmittingRadio == SX12XX_Radio_NONE)
    {
        // No packet will be sent due to LBT / Telem forced off.
        // Defer TXdoneCallback() to prepare for TLM when the IRQ is normally triggered.
        deferExecutionMicros(ExpressLRS_currAirRate_RFperfParams->TOA, Radio.TXdoneCallback);
    }

    return true;
}

int32_t ICACHE_RAM_ATTR HandleFreqCorr(bool value, SX12XX_Radio_Number_t radio)
{
#if defined(MLINK)
    if (OtaIsMlink && !FHSSuseDualBand)
        radio = SX12XX_Radio_1; // MLINK: one shared correction (see ProcessRFPacket); FreqCorrection_2 mirrors it
#endif
    int32_t tempFC = FreqCorrection;
    if (radio == SX12XX_Radio_2)
    {
        tempFC = FreqCorrection_2;
    }

    if (value)
    {
        if (tempFC > FreqCorrectionMin)
        {
            tempFC--; // FREQ_STEP units
            if (tempFC == FreqCorrectionMin)
            {
                DBGLN("Max -FreqCorrection reached!");
            }
        }
    }
    else
    {
        if (tempFC < FreqCorrectionMax)
        {
            tempFC++; // FREQ_STEP units
            if (tempFC == FreqCorrectionMax)
            {
                DBGLN("Max +FreqCorrection reached!");
            }
        }
    }

    if (radio == SX12XX_Radio_1)
    {
        FreqCorrection = tempFC;
    }
    else
    {
        FreqCorrection_2 = tempFC;
    }

    return tempFC;
}

void ICACHE_RAM_ATTR updatePhaseLock()
{
    if (connectionState != disconnected && PFDloop.hasResult())
    {
        int32_t RawOffset = PFDloop.calcResult();
#if defined(MLINK)
        // No wrapping: after a SYNC the timer starts with an immediate tock that already counts as the SYNC frame's end
        // (nonce, hop), so the true error is 'early by frame - ToA(SYNC)', up to ~120 ms at M150. Wrapping that to
        // the short way (-30 ms) moves the tock into the previous frame: one hop behind the TX for good (seen after a
        // fade, where the TX's short 16 B SYNC gives the largest error). Stepping forward a quarter frame per packet
        // is safe: an early tock only means we listen early.
#endif
#if defined(MLINK)
        // MLINK frames are slow (6.7/s at M150): the filters would take ~100 frames to forget the initial phase
        // error (tens of ms) after the timer has already pulled in. Restart them once two raw errors in a row are
        // small, so the connect test sees the lock as soon as it is real.
        if (OtaIsMlink && connectionState == tentative && abs(RawOffset) < 500 && abs(PfdPrevRawOffset) < 500 &&
            (abs(LPF_Offset.value()) > 500 || abs(LPF_OffsetDx.value()) > 10))
        {
            LPF_Offset.init(RawOffset);
            LPF_OffsetDx.init(RawOffset - PfdPrevRawOffset);
        }
#endif
        int32_t Offset = LPF_Offset.update(RawOffset);
        int32_t OffsetDx = LPF_OffsetDx.update(RawOffset - PfdPrevRawOffset);
        PfdPrevRawOffset = RawOffset;

        if (RXtimerState == tim_locked)
        {
            // limit rate of freq offset adjustment
            if (OtaNonce % 8 == 0)
            {
                if (Offset > 0)
                {
                    hwTimer::incFreqOffset();
                }
                else if (Offset < 0)
                {
                    hwTimer::decFreqOffset();
                }
            }
        }

        if (connectionState != connected)
        {
#if defined(MLINK)
            // MLINK: one packet per frame (150 ms at M150). A large negative error means our tock (hop) is late, after
            // the next uplink's start: halving it left a residual that kept us deaf (no more packets to correct with,
            // the lock died). Take those whole; keep halving otherwise (a full step on every measurement overshoots).
            if (OtaIsMlink && RawOffset < -2000)
                hwTimer::phaseShift(RawOffset);
            else
#endif
            hwTimer::phaseShift(RawOffset >> 1);
        }
        else
        {
#if defined(MLINK)
            if (OtaIsMlink && mlinkFastPull)
            {
                mlinkFastPull--;
                LPF_Offset.init(RawOffset);
                LPF_OffsetDx.init(0);
                const int32_t step = RawOffset < -1000 ? -1000 : (RawOffset > 1000 ? 1000 : RawOffset);
                hwTimer::phaseShift(step);
            }
            else
#endif
            hwTimer::phaseShift(Offset >> 2);
        }

        DBGVLN("%d:%d:%d:%d:%d", Offset, RawOffset, OffsetDx, hwTimer::getFreqOffset(), uplinkLQ);
        UNUSED(OffsetDx); // complier warning if no debug
    }

    PFDloop.reset();
}

#if defined(MLINK)
#if defined(BENCH_STATS) && defined(MLINK)
static volatile uint32_t benchC4Def;
static volatile uint32_t benchC4, benchC4N[4], benchC4Start[4], benchC4Dur[4], benchC4Len[4], benchTxStartRx;
static volatile uint32_t benchTkCls, benchDoneN[2], benchDoneMax[2], benchDoneLate[2];
static volatile uint32_t benchTockUs, benchTkN[2], benchTkSum[2], benchTkMin[2] = {~0u, ~0u}, benchTkMax[2], benchTkR2[2];
#endif
static void ICACHE_RAM_ATTR MlinkSendDownlinkFromTick()
{
    // only once connected: while tentative the timer is not phase-locked yet, and a downlink sent from a misplaced
    // tick lands on top of the next uplink, which then starves the PFD of the packets it needs to lock
    if (connectionState == connected && teamraceHasModelMatch && !config.GetForceTlmOff())
    {
        // Check LBT and radio eligibility BEFORE MlinkBuildDownlink so a blocked frame does not commit ARQ/PCR
        // state, and never call Radio.TXnb(..., SX12XX_Radio_NONE) (which drops the radios into FS with no RXnb).
        SX12XX_Radio_Number_t r = mlinkDownlinkRadio();
        const uint8_t mr = MlinkMrMode();
#if defined(MLINK_BENCH_DL_RADIO)
        r = (SX12XX_Radio_Number_t)MLINK_BENCH_DL_RADIO; // bench: downlinks on one radio
#endif
        const SX12XX_Radio_Number_t lbtClear = r != SX12XX_Radio_NONE
            ? LbtChannelIsClear(isDualRadio() ? SX12XX_Radio_All : SX12XX_Radio_1)
            : SX12XX_Radio_NONE;
        const SX12XX_Radio_Number_t prim = mlinkPrimaryRadio();
        SX12XX_Radio_Number_t txMask = SX12XX_Radio_NONE;
        bool allowB = false;
        if (r != SX12XX_Radio_NONE && lbtClear != SX12XX_Radio_NONE)
        {
            if (mr == MLINK_MR_SPEED && isDualRadio())
            {
                if (lbtClear == SX12XX_Radio_All)
                {
                    txMask = SX12XX_Radio_All;
                    allowB = true;
                }
                else if (lbtClear & prim)
                    txMask = prim; // speed with one frequency busy: A alone on primary
            }
            else if (mr == MLINK_MR_REDUNDANCY && geminiMode)
                txMask = lbtClear; // redundancy: the same packet on all clear frequencies
            else if (r & lbtClear)
                txMask = r;
        }
        if (txMask != SX12XX_Radio_NONE)
        {
            // static: this runs in the timer ISR (one caller, never reentered), keep buffers off the ISR stack
            static WORD_ALIGNED_ATTR uint8_t mpkt[RXBuffSize];
            static WORD_ALIGNED_ATTR uint8_t mpktB[RXBuffSize];
            OTA_LinkStats_s ls;
            LinkStatsToOta(&ls);
#if defined(BENCH_STATS)
            const int miss = (mlinkEp && !mlinkEp->gotSinceTx()) ? 1 : 0;
            const uint32_t dt = micros() - benchTockUs;
#endif
            bool hasB = false;
            const uint8_t mlen = MlinkBuildDownlink(mpkt, (uint8_t *)&ls, allowB ? mpktB : nullptr, &hasB);
#if defined(BENCH_STATS)
            benchTkN[miss]++; benchTkSum[miss] += dt;
            if (dt < benchTkMin[miss]) benchTkMin[miss] = dt;
            if (dt > benchTkMax[miss]) benchTkMax[miss] = dt;
            if (r == SX12XX_Radio_2) benchTkR2[miss]++;
            benchTkCls = miss;
            benchC4 = (miss ? 0 : 2) + (benchDlSlot[1] != benchC4Def ? 1 : 0);
            benchC4Def = benchDlSlot[1];
            benchC4Start[benchC4] += micros() - benchTockUs;
            benchC4Len[benchC4] += mlen;
            benchTxStartRx = micros();
#endif
            if (mlen)
            {
                Radio.TxLen = mlen;
                Radio.TxCr = MlinkPktCr();
                if (hasB)
                {
                    // speed: A on whichever radio holds the primary frequency this hop, B on the other
                    if (prim == SX12XX_Radio_1)
                        Radio.TXnb(mpkt, true, mpktB, SX12XX_Radio_All);
                    else
                        Radio.TXnb(mpktB, true, mpkt, SX12XX_Radio_All);
                }
                else
                    Radio.TXnb(mpkt, false, mpkt, txMask);
            }
        }
    }
    // a rate switch announced for the next frame: from the next alarm on the frame has the new length, the tables are
    // the new rate's, and the tock reconfigures the radio before the first new-rate uplink
    const int16_t sw = MlinkSwitchDue(OtaNonce + 1);
    if (sw >= 0)
    {
        const int32_t oldTsUs = (int32_t)MlinkSymUs();
        hwTimer::setIntervalNoAlarm(get_elrs_airRateConfig((uint8_t)sw)->interval);
        MlinkSelectRate((uint8_t)sw);
        const int32_t newTsUs = (int32_t)MlinkSymUs();
        // Modem RX_DONE latency scales ~1 Ts; stepping e.g. M150 (630 us) -> M12 (20 us) leaves the RX ~580 us late
        // (past TOCK_LEAD_US=300 + M12 preamble=236 us). Pull the first new-rate frame earlier by ΔTs.
        if (newTsUs < oldTsUs)
            hwTimer::phaseShift(newTsUs - oldTsUs);
        mlinkRadioSwitchPending = sw;
    }
    hwTimer::setNextTickOffset(MlinkRxNextTickOffsetUs());
}
#endif

void ICACHE_RAM_ATTR HWtimerCallbackTick() // this is 180 out of phase with the other callback, occurs mid-packet reception
{
#if defined(MLINK)
    if (OtaIsMlink)
    {
        // frame mode: every frame has an uplink (counted here) and a downlink (sent here)
        uplinkLQ = LQCalc.getLQ();
        linkStats.uplink_Link_quality = uplinkLQ;
        LQCalc.inc();
        alreadyTLMresp = false;
        mlinkSlotsGot = 0;
        MlinkSendDownlinkFromTick();
        return;
    }
#endif
    if (ExpressLRS_currAirRate_Modparams->numOfSends == 1)
    {
        // Save the LQ value before the inc() reduces it by 1
        uplinkLQ = LQCalc.getLQ();
    } else
    if (!((OtaNonce - 1) % ExpressLRS_currAirRate_Modparams->numOfSends))
    {
        uplinkLQ = LQCalcDVDA.getLQ();
        LQCalcDVDA.inc();
    }

    linkStats.uplink_Link_quality = uplinkLQ;
    // Only advance the LQI period counter if we didn't send Telemetry this period
    if (!alreadyTLMresp)
        LQCalc.inc();

    alreadyTLMresp = false;
}

//////////////////////////////////////////////////////////////
// flip to the other antenna
// no-op if GPIO_PIN_ANT_CTRL not defined
static inline void switchAntenna()
{
    if (GPIO_PIN_ANT_CTRL != UNDEF_PIN && config.GetAntennaMode() == 2)
    {
        // 0 and 1 is use for gpio_antenna_select
        // 2 is diversity
        antenna = !antenna;
        (antenna == 0) ? LPF_UplinkRSSI0.reset() : LPF_UplinkRSSI1.reset(); // discard the outdated value after switching
        digitalWrite(GPIO_PIN_ANT_CTRL, antenna);
    }
}

static void ICACHE_RAM_ATTR updateDiversity()
{

    if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
    {
        if(config.GetAntennaMode() == 2)
        {
            // 0 and 1 is use for gpio_antenna_select
            // 2 is diversity
            static int32_t prevRSSI;        // saved rssi so that we can compare if switching made things better or worse
            static int32_t antennaLQDropTrigger;
            static int32_t antennaRSSIDropTrigger;
            int32_t rssi = (antenna == 0) ? LPF_UplinkRSSI0.value() : LPF_UplinkRSSI1.value();
            int32_t otherRSSI = (antenna == 0) ? LPF_UplinkRSSI1.value() : LPF_UplinkRSSI0.value();

            //if rssi dropped by the amount of DIVERSITY_ANTENNA_RSSI_TRIGGER
            if ((rssi < (prevRSSI - DIVERSITY_ANTENNA_RSSI_TRIGGER)) && antennaRSSIDropTrigger >= DIVERSITY_ANTENNA_INTERVAL)
            {
                switchAntenna();
                antennaLQDropTrigger = 1;
                antennaRSSIDropTrigger = 0;
            }
            else if (rssi > prevRSSI || antennaRSSIDropTrigger < DIVERSITY_ANTENNA_INTERVAL)
            {
                prevRSSI = rssi;
                antennaRSSIDropTrigger++;
            }

            // if we didn't get a packet switch the antenna
            if (!LQCalc.currentIsSet() && antennaLQDropTrigger == 0)
            {
                switchAntenna();
                antennaLQDropTrigger = 1;
                antennaRSSIDropTrigger = 0;
            }
            else if (antennaLQDropTrigger >= DIVERSITY_ANTENNA_INTERVAL)
            {
                // We switched antenna on the previous packet, so we now have relatively fresh rssi info for both antennas.
                // We can compare the rssi values and see if we made things better or worse when we switched
                if (rssi < otherRSSI)
                {
                    // things got worse when we switched, so change back.
                    switchAntenna();
                    antennaLQDropTrigger = 1;
                    antennaRSSIDropTrigger = 0;
                }
                else
                {
                    // all good, we can stay on the current antenna. Clear the flag.
                    antennaLQDropTrigger = 0;
                }
            }
            else if (antennaLQDropTrigger > 0)
            {
                antennaLQDropTrigger ++;
            }
        }
        else
        {
            digitalWrite(GPIO_PIN_ANT_CTRL, config.GetAntennaMode());
            antenna = config.GetAntennaMode();
        }
    }
    if (GPIO_PIN_ANT_GROUP != UNDEF_PIN)
    {
        digitalWrite(GPIO_PIN_ANT_GROUP, config.GetAntennaGroup());
    }
}

void ICACHE_RAM_ATTR HWtimerCallbackTock()
{
#if defined(BENCH_STATS) && defined(MLINK)
    benchTockUs = micros();
#endif
    PFDloop.intEvent(micros()); // our internal osc just fired

    if (ExpressLRS_currAirRate_Modparams->numOfSends > 1 && !(OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends))
    {
        if (LQCalcDVDA.currentIsSet())
        {
            crsfRCFrameAvailable();
            if (teamraceHasModelMatch)
                servoNewChannelsAvailable();
        }
        else
        {
            crsfRCFrameMissed();
        }
    }
    else if (ExpressLRS_currAirRate_Modparams->numOfSends == 1)
    {
        if (!LQCalc.currentIsSet())
        {
            crsfRCFrameMissed();
        }
    }

    // For any serial drivers that need to send on a regular cadence (i.e. CRSF to betaflight)
    sendImmediateRC();

    OtaNonce++;
#if defined(MLINK)
    if (mlinkRadioSwitchPending >= 0)
    {
        const uint8_t sw = (uint8_t)mlinkRadioSwitchPending;
        mlinkRadioSwitchPending = -1;
        mlinkSwitchSeq++;
        mlinkApplyRadioRate(sw);
        mlinkFastPull = 4;
        ExpressLRS_nextAirRateIndex = sw; // the loop must not treat this as a forced rate change
        mlinkSwitchSeq++;
        Radio.RXnb();
    }
#endif
    HandleFHSS();
    updateDiversity();
#if defined(MLINK)
    // frame mode: the downlink goes out from the tick, after this frame's uplink
    bool tlmSent = OtaIsMlink ? false : HandleSendDataDl();
#else
    bool tlmSent = HandleSendDataDl();
#endif
    updatePhaseLock();

    #if defined(DEBUG_RX_SCOREBOARD)
    static bool lastPacketWasTelemetry = false;
    if (!LQCalc.currentIsSet() && !lastPacketWasTelemetry)
        DBGW(lastPacketCrcError ? '.' : '_');
    lastPacketCrcError = false;
    lastPacketWasTelemetry = tlmSent;
    #else
    UNUSED(tlmSent);
    #endif
}

void LostConnection(bool resumeRx)
{
    DBGLN("lost conn fc=%d fo=%d", FreqCorrection, hwTimer::getFreqOffset());

    setConnectionState(disconnected); //set lost connection
    RXtimerState = tim_disconnected;
    hwTimer::resetFreqOffset();
    PfdPrevRawOffset = 0;
    GotConnectionMillis = 0;
    uplinkLQ = 0;
    LQCalc.reset();
    LQCalcDVDA.reset();
    LPF_Offset.init(0);
    LPF_OffsetDx.init(0);
    alreadyTLMresp = false;
    OtaResetChannelDataComplete();
#if defined(MLINK)
    // a switch heard before the loss is void: the TX drops its own, and both meet on the rendezvous rung
    MlinkCancelSwitch();
#endif

    if (!InBindingMode)
    {
        if (hwTimer::running)
        {
#if defined(MLINK)
            // time it just after the tock(), but never wait longer than a frame and a bit: a timer that stopped
            // firing would otherwise hang the loop here until the watchdog resets us
            const uint32_t spinStart = micros();
            const uint32_t spinMaxUs = ExpressLRS_currAirRate_Modparams->interval + 5000;
            while (micros() - PFDloop.getIntEventTime() > 250 && micros() - spinStart < spinMaxUs);
#else
            while(micros() - PFDloop.getIntEventTime() > 250); // time it just after the tock()
#endif
            hwTimer::stop();
        }
#if defined(MLINK)
        mlinkRadioSwitchPending = -1; // a switch armed at the last tick is void too (the timer is stopped now)
#endif
        SetRFLinkRate(ExpressLRS_nextAirRateIndex, false); // also sets to initialFreq
        // If not resumRx, Radio will be left in SX127x_OPMODE_STANDBY / SX1280_MODE_STDBY_XOSC
        if (resumeRx)
        {
            Radio.RXnb();
        }
    }
}

void ICACHE_RAM_ATTR TentativeConnection(unsigned long now)
{
    PFDloop.reset();
#if defined(MLINK)
    if (OtaIsMlink)
    {
        MlinkCancelSwitch();
        mlinkRadioSwitchPending = -1;
        mlinkFastPull = 0;
    }
#endif
    setConnectionState(tentative);
    connectionHasModelMatch = false;
    ChannelDataReset();
    OtaResetChannelDataComplete();
    RXtimerState = tim_disconnected;
    DBGLN("tentative conn");
    PfdPrevRawOffset = 0;
    LPF_Offset.init(0);
    SnrMean.reset();
    RFmodeLastCycled = now; // give another 3 sec for lock to occur

    // Use this rate as the initial rate next time if we connected on it
    config.SetRateInitialIdx(ExpressLRS_nextAirRateIndex);
    // And stop counting toward binding mode
    if (config.GetPowerOnCounter() != 0)
    {
        config.SetPowerOnCounter(0);
    }

    // The caller MUST call hwTimer::resume(). It is not done here because
    // the timer ISR will fire immediately and preempt any other code
}

void GotConnection(unsigned long now)
{
    if (connectionState == connected)
    {
        return; // Already connected
    }

    LockRFmode = firmwareOptions.lock_on_first_connection;
#if defined(MLINK)
    // MLINK changes rate while connected (seamless switch, auto-rate): a rate locked at the first connection would
    // leave the RX deaf forever after one missed switch, so it always keeps scanning when the link is lost
    if (OtaIsMlink)
        LockRFmode = false;
#endif

    setConnectionState(connected); //we got a packet, therefore no lost connection
    RXtimerState = tim_tentative;
    GotConnectionMillis = now;
    webserverPreventAutoStart = true;

    if (firmwareOptions.is_airport)
    {
        ((SerialAirPort *)serialIO)->apInputBuffer.flush();
        ((SerialAirPort *)serialIO)->apOutputBuffer.flush();
    }

    DBGLN("got conn");
}

static void ICACHE_RAM_ATTR ProcessRfPacket_RC(OTA_Packet_s const * const otaPktPtr)
{
    // Must be fully connected to process RC packets, prevents processing RC
    // during sync, where packets can be received before connection
    if (connectionState != connected || SwitchModePending)
        return;

    bool telemetryConfirmValue = OtaUnpackChannelData(otaPktPtr, ChannelData);
    DataDlSender.ConfirmCurrentPayload(telemetryConfirmValue);

    bool const channelDataComplete = OtaIsChannelDataComplete(ChannelData);

    // No channels packets to the FC or PWM pins if no model match
    if (connectionHasModelMatch && channelDataComplete)
    {
        if (ExpressLRS_currAirRate_Modparams->numOfSends == 1)
        {
            crsfRCFrameAvailable();
            // teamrace is only checked for servos because the teamrace model select logic only runs
            // when new frames are available, and will decide later if the frame will be forwarded
            if (teamraceHasModelMatch)
                servoNewChannelsAvailable();
        }
        else if (!LQCalcDVDA.currentIsSet())
        {
            LQCalcDVDA.add();
        }
        #if defined(DEBUG_RCVR_LINKSTATS)
        debugRcvrLinkstatsPending = true;
        #endif
    }
}

void ICACHE_RAM_ATTR OnELRSBindMSP(uint8_t* newUid4)
{
    // Binding over MSP only contains 4 bytes due to packet size limitations, clear out any leading bytes
    UID[0] = 0;
    UID[1] = 0;
    for (unsigned i = 0; i < 4; i++)
    {
        UID[i + 2] = newUid4[i];
    }

    DBGLN("New UID = %u, %u, %u, %u, %u, %u", UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);

    // Set new UID in eeprom
    // EEPROM commit will happen on the main thread in ExitBindingMode()
    config.SetUID(UID);
}

static void ICACHE_RAM_ATTR ProcessRfPacket_DataUl(OTA_Packet_s const * const otaPktPtr)
{
    if (firmwareOptions.is_airport)
    {
        OtaUnpackAirportData(otaPktPtr, &((SerialAirPort *)serialIO)->apOutputBuffer);
        return;
    }

    uint8_t packageIndex;
    uint8_t const * payload;
    uint8_t dataLen;
    if (OtaIsFullRes)
    {
        packageIndex = otaPktPtr->full.data_ul.packageIndex;
        payload = otaPktPtr->full.data_ul.payload;
        dataLen = sizeof(otaPktPtr->full.data_ul.payload);
        if (config.GetSerialProtocol() == PROTOCOL_MAVLINK)
        {
            DataDlSender.ConfirmCurrentPayload(otaPktPtr->full.data_ul.stubbornAck);
        }
    }
    else
    {
        packageIndex = otaPktPtr->std.data_ul.packageIndex;
        payload = otaPktPtr->std.data_ul.payload;
        dataLen = sizeof(otaPktPtr->std.data_ul.payload);
        if (config.GetSerialProtocol() == PROTOCOL_MAVLINK)
        {
            DataDlSender.ConfirmCurrentPayload(otaPktPtr->std.data_ul.stubbornAck);
        }
    }

    // Always examine DATA type packets for bind information if in bind mode
    // [1] is the package index, first packet of the MSP
    if (InBindingMode && packageIndex == 1 && payload[0] == MSP_ELRS_BIND)
    {
        OnELRSBindMSP((uint8_t *)&payload[1]);
        return;
    }

    // Must be fully connected to process uplink data, prevents processing data
    // during sync, where packets can be received before connection
    if (connectionState == connected)
    {
        DataUlReceiver.ReceiveData(packageIndex, payload, dataLen);
    }
}

static void ICACHE_RAM_ATTR updateSwitchModePendingFromOta(uint8_t newSwitchMode)
{
    if (OtaSwitchModeCurrent == newSwitchMode)
    {
        // Cancel any switch if pending
        SwitchModePending = 0;
        return;
    }

    // One is added to the mode because SwitchModePending==0 means no switch pending
    // and that's also a valid switch mode. The 1 is removed when this is handled.
    // A negative SwitchModePending means not to switch yet
    int8_t newSwitchModePending = -(int8_t)newSwitchMode - 1;

    // Switch mode can be changed while disconnected
    // OR there are two sync packets with the same new switch mode,
    // as a "confirm". No RC packets are processed until
    if (connectionState == disconnected ||
        SwitchModePending == newSwitchModePending)
    {
        // Add one to the mode because SwitchModePending==0 means no switch pending
        // and that's also a valid switch mode. The 1 is removed when this is handled
        SwitchModePending = newSwitchMode + 1;
    }
    else
    {
        // Save the negative version of the new switch mode to compare
        // against on the next SYNC packet, but do not switch yet
        SwitchModePending = newSwitchModePending;
    }
}

#if defined(BENCH_STATS)
static volatile uint32_t benchSyncNonce, benchSyncFhss, benchSyncMm, benchSyncNonceRx, benchSyncNonceTx, benchSyncFhssRx, benchSyncFhssTx;
static volatile uint32_t benchSyncIn, benchSyncUid, benchSyncRate, benchSyncTent, benchSyncLastRate, benchSyncLastState;
#endif
static bool ICACHE_RAM_ATTR ProcessRfPacket_SYNC(uint32_t const now, OTA_Sync_s const * const otaSync)
{
#if defined(BENCH_STATS)
    benchSyncIn++; benchSyncLastRate = otaSync->rfRateEnum; benchSyncLastState = connectionState;
#endif
    // Verify the first byte of the binding ID, which should always match
    if (otaSync->UID4 != UID[4])
    {
#if defined(BENCH_STATS)
        benchSyncUid++;
#endif
        return false;
    }

    // The third byte will be XORed with inverse of the ModelId if ModelMatch is on
    // Only require the first 18 bits of the UID to match to establish a connection
    // but the last 6 bits must modelmatch before sending any data to the FC
    if ((otaSync->UID5 & ~MODELMATCH_MASK) != (UID[5] & ~MODELMATCH_MASK))
        return false;

    // Check the any proposed packet rate switch and verify the hardware has a valid config
    // and hardware frontend for it. Ignore the mode switch if not valid.
    uint8_t proposedRateIdx;
    expresslrs_RFrates_e proposedRateEnum = (expresslrs_RFrates_e)otaSync->rfRateEnum;
    if (!enumRatetoIndex(proposedRateEnum, proposedRateIdx)
        || !isSupportedRFRate(proposedRateIdx))
    {
        DBGLN("Unsupported rate %u", proposedRateEnum);
#if defined(BENCH_STATS)
        benchSyncRate++;
#endif
        return false;
    }

    LastSyncPacket = now;
#if defined(DEBUG_RX_SCOREBOARD)
    DBGW('s');
#endif

    // The serial protocol is the user's choice and the link never changes it: a MAVLink RX only links with a TX
    // in MAVLink mode (MLINK) and any other RX only with a TX in Normal mode. A mismatch is no link, not a
    // silently rewritten FC port.
    if ((otaSync->otaProtocol == TX_MAVLINK_MODE) != (config.GetSerialProtocol() == PROTOCOL_MAVLINK))
        return false;

    // MLINK: Gemini follows the multi-radio mode in every uplink. Writing the TX's flag into our config here made a
    // mode change a config change, and the loop drops the link to commit it.
#if defined(MLINK)
    if (isDualRadio() && !OtaIsMlink)
#else
    if (isDualRadio())
#endif
    {
        config.SetAntennaMode(otaSync->geminiMode);
    }

    // Will change the packet air rate in loop() if this changes
    ExpressLRS_nextAirRateIndex = proposedRateIdx;
    updateSwitchModePendingFromOta(otaSync->switchEncMode);

    // Update TLM ratio, should never be TLM_RATIO_STD/DISARMED, the TX calculates the correct value for the RX
    expresslrs_tlm_ratio_e TLMrateIn = (expresslrs_tlm_ratio_e)(otaSync->newTlmRatio + (uint8_t)TLM_RATIO_NO_TLM);
    uint8_t TlmDenom = TLMratioEnumToValue(TLMrateIn);
    if (ExpressLRS_currTlmDenom != TlmDenom)
    {
        DBGLN("New TLMrate 1:%u", TlmDenom);
        ExpressLRS_currTlmDenom = TlmDenom;
        telemBurstValid = false;
    }

    // modelId = 0xff indicates modelMatch is disabled, the XOR does nothing in that case
    uint8_t modelXor = (~config.GetModelId()) & MODELMATCH_MASK;
    bool modelMatched = otaSync->UID5 == (UID[5] ^ modelXor);
    DBGVLN("MM %u=%u %d", otaSync->UID5, UID[5], modelMatched);

#if defined(BENCH_STATS)
    if (connectionState != disconnected)
    {
        if (OtaNonce != otaSync->nonce) { benchSyncNonce++; benchSyncNonceRx = OtaNonce; benchSyncNonceTx = otaSync->nonce; }
        if (FHSSgetCurrIndex() != otaSync->fhssIndex) { benchSyncFhss++; benchSyncFhssRx = FHSSgetCurrIndex(); benchSyncFhssTx = otaSync->fhssIndex; }
        if (connectionHasModelMatch != modelMatched) benchSyncMm++;
    }
#endif
    if (connectionState == disconnected
        || OtaNonce != otaSync->nonce
        || FHSSgetCurrIndex() != otaSync->fhssIndex
        || connectionHasModelMatch != modelMatched)
    {
        //DBGLN("\r\n%ux%ux%u", OtaNonce, otaSync->nonce, otaSync->fhssIndex);
        FHSSsetCurrIndex(otaSync->fhssIndex);
        OtaNonce = otaSync->nonce;
#if defined(BENCH_STATS)
        benchSyncTent++;
#endif
        TentativeConnection(now);
        // connectionHasModelMatch must come after TentativeConnection, which resets it
        connectionHasModelMatch = modelMatched;
        return true;
    }

    return false;
}

#if defined(BENCH_STATS)
volatile uint32_t benchRxHwFail, benchRxCrcFail, benchRxMlinkOk, benchRxStdOk, benchRxLastLen;
volatile uint32_t benchRxIrq, benchRxLenHist[9], benchRxEarly; // every RX_DONE, by length/8; early = skipped (LQ set)
#endif
bool ICACHE_RAM_ATTR ProcessRFPacket(SX12xxDriverCommon::rx_status const status)
{
#if defined(BENCH_STATS)
    benchRxLastLen = Radio.RXdataLength;
    if (status != SX12xxDriverCommon::SX12XX_RX_OK)
        benchRxHwFail++;
#endif
    if (status != SX12xxDriverCommon::SX12XX_RX_OK)
    {
        DBGVLN("HW CRC error");
        #if defined(DEBUG_RX_SCOREBOARD)
            lastPacketCrcError = true;
        #endif
        return false;
    }
    uint32_t const beginProcessing = micros();

    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s * const)Radio.RXdataBuffer;
    OTA_Packet_s * const otaPktPtrSecond = (OTA_Packet_s * const)Radio.RXdataBufferSecond;

#if defined(MLINK)
    // MLINK: anything that is not a (padded) SYNC is an MLINK packet; SYNC keeps the OTA8 layout in its first 13 bytes
    const bool isMlinkPkt = OtaIsMlink && (Radio.RXdataBuffer[0] & 0x03) != PACKET_TYPE_SYNC;
#if defined(MLINK_BENCH_RX_DROP)
    // bench: the RX discards this share of good MLINK packets as if they failed CRC (misses with the TX untouched)
    static uint32_t rxDropRng = 0x9E3779B9;
    rxDropRng ^= rxDropRng << 13; rxDropRng ^= rxDropRng >> 17; rxDropRng ^= rxDropRng << 5;
    const bool benchDrop = isMlinkPkt && connectionState == connected && (rxDropRng % 100) < MLINK_BENCH_RX_DROP;
#else
    const bool benchDrop = false;
#endif
    if (benchDrop || (isMlinkPkt ? (Radio.RXdataLength < 17 || !MlinkCrcOk(Radio.RXdataBuffer, Radio.RXdataLength))
                                 : ((OtaIsMlink && Radio.RXdataLength < OTA8_PACKET_SIZE) || !OtaValidatePacketCrc(otaPktPtr))))
#else
    if (!OtaValidatePacketCrc(otaPktPtr))
#endif
    {
        DBGVLN("CRC error");
#if defined(BENCH_STATS)
        benchRxCrcFail++;
#endif
        #if defined(DEBUG_RX_SCOREBOARD)
            lastPacketCrcError = true;
        #endif
        return false;
    }

    // The extEvent defines where TOCK timer ISR is to be synced to, i.e. where the packet period begins.
    // For rates where the TOA is longer than half the packet period schedule the TOCK for rougly 1x TOA before
    // the TX's end of the period so telemetry is received by the TX in the correct period. For all others,
    // schedule TOCK to be PACKET_TO_TOCK_SLACK (us) after RX packet reception.
    int32_t slack = std::max(ExpressLRS_currAirRate_Modparams->interval - 2 * ExpressLRS_currAirRate_RFperfParams->TOA, (int32_t)PACKET_TO_TOCK_SLACK);
#if defined(MLINK)
    // frame mode: the tock lands just before the next uplink (after our own downlink), from this uplink's start
    if (OtaIsMlink)
        slack = MlinkPfdSlackUs(Radio.RXdataLength, isMlinkPkt && (Radio.RXdataBuffer[0] & 0x80));
    if (!(OtaIsMlink && mlinkSlotsGot)) // speed mode: do not let the second slot overwrite the first slot's phase
#endif
    PFDloop.extEvent(beginProcessing + slack);
#if defined(BENCH_STATS) && defined(MLINK)
    if (isMlinkPkt) benchRxMlinkOk++; else benchRxStdOk++;
#endif

    doStartTimer = false;
    unsigned long now = millis();

    LastValidPacket = now;

    Radio.CheckForSecondPacket();
    if (Radio.hasSecondRadioGotData)
    {
#if defined(MLINK)
        // an MLINK packet has its own CRC (the OTA one always failed, so the second radio never counted: no RSSI 2,
        // no strongest-radio choice for the downlink, no FEI from the other radio)
        const bool secondOk = isMlinkPkt ? (Radio.RXdataLengthSecond >= 17 && MlinkCrcOk(Radio.RXdataBufferSecond, Radio.RXdataLengthSecond))
                                         : ((!OtaIsMlink || Radio.RXdataLengthSecond >= OTA8_PACKET_SIZE) && OtaValidatePacketCrc(otaPktPtrSecond));
#else
        const bool secondOk = OtaValidatePacketCrc(otaPktPtrSecond);
#endif
        if (!secondOk)
        {
            Radio.hasSecondRadioGotData = false;
        }
    }

#if defined(MLINK)
    if (isMlinkPkt)
    {
        if ((Radio.RXdataBuffer[0] & 0x03) == PACKET_TYPE_RCDATA)
        {
            // bytes 0..10 are an OTA8 RC block, with byte 0 shared with the MLINK flags (MlinkRcByte0ToAir)
            WORD_ALIGNED_ATTR OTA_Packet_s rc;
            memcpy(&rc, Radio.RXdataBuffer, 11);
            ((uint8_t *)&rc)[0] = MlinkRcByte0FromAir(Radio.RXdataBuffer[0]);
            ProcessRfPacket_RC(&rc);
        }
        mlinkSlotsGot |= (Radio.RXdataBuffer[0] & 0x10) ? 2 : 1;
        if (connectionState == connected)
            MlinkOnPacket(Radio.RXdataBuffer, Radio.RXdataLength);
    }
    else
#endif
    switch (otaPktPtr->std.type)
    {
    case PACKET_TYPE_RCDATA: //Standard RC Data Packet
        ProcessRfPacket_RC(otaPktPtr);
        break;
    case PACKET_TYPE_SYNC: //sync packet from master
        doStartTimer = ProcessRfPacket_SYNC(now,
            OtaIsFullRes ? &otaPktPtr->full.sync.sync : &otaPktPtr->std.sync)
            && !InBindingMode;
        break;
    case PACKET_TYPE_DATA:
        ProcessRfPacket_DataUl(otaPktPtr);
        break;
    default:
        break;
    }

    // Store the LQ/RSSI/Antenna
    Radio.GetLastPacketStats();
#if defined(MLINK)
    if (isMlinkPkt)
        mlinkNoteRxRadio();
#endif
    getRFlinkInfo();

    // Adjusts FreqCorrection for RX freq offset
    if (Radio.FrequencyErrorAvailable())
    {
    #if defined(RADIO_SX127X)
        int32_t tempFreqCorrection = HandleFreqCorr(Radio.GetFrequencyErrorbool(Radio.GetProcessingPacketRadio()), Radio.GetProcessingPacketRadio());
        // Teamp900 also needs to adjust its demood PPM
        Radio.SetPPMoffsetReg(tempFreqCorrection, Radio.GetProcessingPacketRadio());

        if (Radio.hasSecondRadioGotData)
        {
            SX12XX_Radio_Number_t secondRadio = Radio.GetProcessingPacketRadio() == SX12XX_Radio_1 ? SX12XX_Radio_2 : SX12XX_Radio_1;
            tempFreqCorrection = HandleFreqCorr(Radio.GetFrequencyErrorbool(secondRadio), secondRadio);
            Radio.SetPPMoffsetReg(tempFreqCorrection, secondRadio);
        }
    #else
        // FreqCorrection corrects the primary frequency, FreqCorrection_2 the gemini one (FHSS.h). In Gemini the radios
        // swap frequencies every hop, so a radio's error must update the correction of the frequency it was tuned to,
        // not "its" variable: otherwise half its measurements land on a correction they don't depend on and it
        // random-walks to the limit (MLINK, explicit header + FEI: FreqCorrection_2 ran to -1008, the link never
        // acquired). Stock implicit-header rates have no FEI, so they never hit this.
        SX12XX_Radio_Number_t r1 = Radio.GetProcessingPacketRadio();
        SX12XX_Radio_Number_t r2 = r1 == SX12XX_Radio_1 ? SX12XX_Radio_2 : SX12XX_Radio_1;
        SX12XX_Radio_Number_t c1 = r1, c2 = r2;
#if defined(MLINK)
        if (OtaIsMlink && !FHSSuseDualBand)
        {
            // MLINK: one TX/RX oscillator offset (both radios of a board share a reference), one correction for both
            // frequencies. Correct only from a radio that was tuned with FreqCorrection, i.e. one on the primary
            // frequency (both radios when not in Gemini). The stock per-radio variables have no feedback here:
            // outside Gemini radio 2 is tuned with FreqCorrection yet updated FreqCorrection_2, which random-walked
            // to -1008 (~-200 kHz) and then broke the gemini frequency the moment Gemini came on.
            const SX12XX_Radio_Number_t prim = geminiMode ? mlinkPrimaryRadio() : r1;
            if (r1 == prim)
                HandleFreqCorr(Radio.GetFrequencyErrorbool(r1), SX12XX_Radio_1);
            else if (Radio.hasSecondRadioGotData)
                HandleFreqCorr(Radio.GetFrequencyErrorbool(r2), SX12XX_Radio_1);
            FreqCorrection_2 = FreqCorrection;
        }
        else
#endif
        {
        HandleFreqCorr(Radio.GetFrequencyErrorbool(r1), c1);

        if (Radio.hasSecondRadioGotData)
        {
            HandleFreqCorr(Radio.GetFrequencyErrorbool(r2), c2);
        }
        }
    #endif
    }

    // Received a packet, that's the definition of LQ
    LQCalc.add();
    // Extend sync duration since we've received a packet at this rate
    // but do not extend it indefinitely
    RFmodeCycleMultiplier = RFmodeCycleMultiplierSlow;

#if defined(DEBUG_RX_SCOREBOARD)
    if (otaPktPtr->std.type != PACKET_TYPE_SYNC) DBGW(connectionHasModelMatch ? 'R' : 'r');
#endif

    return true;
}

bool ICACHE_RAM_ATTR RXdoneISR(SX12xxDriverCommon::rx_status const status)
{
#if defined(BENCH_STATS)
    benchRxIrq++;
    benchRxLenHist[Radio.RXdataLength / 8 < 8 ? Radio.RXdataLength / 8 : 8]++;
#endif
#if defined(MLINK)
    // multi-radio speed: the other slot's packet (B after A or A after B) is new data, not a diversity copy
    const bool mlinkOtherSlot = OtaIsMlink && MlinkMrMode() == MLINK_MR_SPEED && (Radio.RXdataBuffer[0] & 0x03) != PACKET_TYPE_SYNC &&
                                !(mlinkSlotsGot & ((Radio.RXdataBuffer[0] & 0x10) ? 2 : 1));
#else
    const bool mlinkOtherSlot = false;
#endif
    if (LQCalc.currentIsSet() && connectionState == connected && !mlinkOtherSlot)
    {
#if defined(BENCH_STATS)
        benchRxEarly++;
#endif
        return false; // Already received a packet, do not run ProcessRFPacket() again.
    }

    if (ProcessRFPacket(status))
    {
        if (doStartTimer)
        {
            doStartTimer = false;
            hwTimer::resume(); // will throw an interrupt immediately
        }

        return true;
    }
    return false;
}

#if defined(BENCH_STATS)
volatile uint32_t benchRxTxDone;
#endif
void ICACHE_RAM_ATTR TXdoneISR()
{
#if defined(BENCH_STATS)
    benchRxTxDone++;
#if defined(MLINK)
    if (OtaIsMlink)
    {
        // downlink end vs this frame's start (the tock before its uplink): late = inside the last 1.5 ms of the frame
        const uint32_t dtd = micros() - benchTockUs, c = benchTkCls;
        benchC4N[benchC4]++;
        benchC4Dur[benchC4] += micros() - benchTxStartRx;
        benchDoneN[c]++;
        if (dtd > benchDoneMax[c]) benchDoneMax[c] = dtd;
        // benchTockUs leads uplink air start by MLINK_TOCK_LEAD_US (300 us), so GUARD (1500 us) before next uplink is 1200 us before next tock
        if (dtd + 1200 > MlinkFrameUs()) benchDoneLate[c]++;
    }
#endif
#endif
    Radio.RXnb();
    LbtCcaTimerStart();
#if defined(DEBUG_RX_SCOREBOARD)
    DBGW('T');
#endif
}

/**
 * Process the assembled uplink data packet in DataUlBuffer[]
 **/
void DataUlReceiveComplete()
{
    switch (DataUlBuffer[0])
    {
    case MSP_ELRS_SET_RX_WIFI_MODE: //0x0E
        // The MSP packet needs to be ACKed so the TX doesn't
        // keep sending it, so defer the switch to wifi
        deferExecutionMillis(500, []() {
            setWifiUpdateMode();
        });
        break;
    case MSP_ELRS_MAVLINK_TLM: // 0xFD
        // raw mavlink data
        if (serialMavlink != nullptr)
        {
            serialMavlink->forwardMessage(DataUlBuffer);
        }
        break;
    default:
        //handle received CRSF package
        const auto receivedHeader = (crsf_header_t *) DataUlBuffer;
        crsfRouter.processMessage(&otaConnector, receivedHeader);

    }

    DataUlReceiver.Unlock();
}

static void setupSerial()
{
    bool sbusSerialOutput = false;
	bool sumdSerialOutput = false;
    bool mavlinkSerialOutput = false;
    bool hottTlmSerial = false;

    if (OPT_CRSF_RCVR_NO_SERIAL)
    {
        // For PWM receivers with no serial pins defined, only turn on the Serial port if logging is on
        #if defined(DEBUG_LOG) || defined(DEBUG_RCVR_LINKSTATS)
        #if defined(PLATFORM_ESP32_S3) && !defined(ESP32_S3_USB_JTAG_ENABLED)
        // Requires pull-down on GPIO3.  If GPIO3 has a pull-up (for JTAG) this doesn't work.
        USBSerial.begin(serialBaud);
        BackpackOrLogStrm = &USBSerial;
        #else
        Serial.begin(serialBaud);
        BackpackOrLogStrm = &Serial;
        #endif
        #else
        BackpackOrLogStrm = new NullStream();
        #endif
        serialIO = new SerialNOOP();
        return;
    }
    if (config.GetSerialProtocol() == PROTOCOL_CRSF || config.GetSerialProtocol() == PROTOCOL_INVERTED_CRSF || firmwareOptions.is_airport)
    {
        serialBaud = firmwareOptions.uart_baud;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_SBUS || config.GetSerialProtocol() == PROTOCOL_INVERTED_SBUS || config.GetSerialProtocol() == PROTOCOL_DJI_RS_PRO)
    {
        sbusSerialOutput = true;
        serialBaud = 100000;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_SUMD)
    {
        sumdSerialOutput = true;
        serialBaud = 115200;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_MAVLINK)
    {
        mavlinkSerialOutput = true;
        serialBaud = 460800;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_MSP_DISPLAYPORT)
    {
        serialBaud = 115200;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_HOTT_TLM)
    {
        hottTlmSerial = true;
        serialBaud = 19200;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_SCORPION_TLM)
    {
        serialBaud = 38400;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_GPS)
    {
        serialBaud = 115200;
    }
    bool invert = config.GetSerialProtocol() == PROTOCOL_SBUS || config.GetSerialProtocol() == PROTOCOL_INVERTED_CRSF || config.GetSerialProtocol() == PROTOCOL_DJI_RS_PRO;

#if defined(PLATFORM_ESP8266)
    SerialConfig serialConfig = SERIAL_8N1;

    if(sbusSerialOutput)
    {
        serialConfig = SERIAL_8E2;
    }
    else if(hottTlmSerial)
    {
        serialConfig = SERIAL_8N2;
    }

    SerialMode mode = (sbusSerialOutput || sumdSerialOutput)  ? SERIAL_TX_ONLY : SERIAL_FULL;
    Serial.begin(serialBaud, serialConfig, mode, -1, invert);
#elif defined(PLATFORM_ESP32)
    uint32_t serialConfig = SERIAL_8N1;

    if(sbusSerialOutput)
    {
        serialConfig = SERIAL_8E2;
    }
    else if(hottTlmSerial)
    {
        serialConfig = SERIAL_8N2;
    }

    // ARDUINO_CORE_INVERT_FIX PT2
    #if defined(ARDUINO_CORE_INVERT_FIX)
    if(invert == false)
    {
        uart_set_line_inverse(0, UART_SIGNAL_INV_DISABLE);
    }
    #endif
    // ARDUINO_CORE_INVERT_FIX PT2 end

#if defined(MLINK)
    // MLINK MAVLink: the FC streams at full UART rate during FTP/param bursts. Arduino's default 256-byte ring and
    // 120/128 FIFO-full threshold overrun under radio-ISR latency (bench: 1-5 bad frames/s at 460800).
    if (mavlinkSerialOutput)
        Serial.setRxBufferSize(4096);
#endif
    Serial.begin(serialBaud, serialConfig, GPIO_PIN_RCSIGNAL_RX, GPIO_PIN_RCSIGNAL_TX, invert);
#if defined(MLINK)
    if (mavlinkSerialOutput)
        Serial.setRxFIFOFull(32);
#endif
#endif

    if (firmwareOptions.is_airport)
    {
        serialIO = new SerialAirPort(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }
    else if (sbusSerialOutput)
    {
        serialIO = new SerialSBUS(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }
    else if (sumdSerialOutput)
    {
        serialIO = new SerialSUMD(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }
    else if (mavlinkSerialOutput)
    {
        serialMavlink = new SerialMavlink(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
        serialIO = serialMavlink;
    }
    else if (config.GetSerialProtocol() == PROTOCOL_MSP_DISPLAYPORT)
    {
        serialIO = new SerialDisplayport(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }
    else if (config.GetSerialProtocol() == PROTOCOL_GPS)
    {
        // Serial(0) is always assigned in a way that it uses two pins, only Serial1 is allowed to not have both RX/TX
        const int8_t gpsTxPin = (GPIO_PIN_RCSIGNAL_TX == UNDEF_PIN) ? U0TXD_GPIO_NUM : GPIO_PIN_RCSIGNAL_TX;
        serialIO = new SerialGPS(SERIAL_PROTOCOL_RX, gpsTxPin);
    }
    else if (hottTlmSerial)
    {
        serialIO = new SerialHoTT_TLM(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }
    else if (config.GetSerialProtocol() == PROTOCOL_SCORPION_TLM)
    {
        serialIO = new SerialScorpion_TLM(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }
    else
    {
        serialIO = new SerialCRSF(SERIAL_PROTOCOL_TX, SERIAL_PROTOCOL_RX);
    }

#if defined(DEBUG_ENABLED)
#if defined(PLATFORM_ESP32_S3) || defined(PLATFORM_ESP32_C3)
    USBSerial.begin(460800);
    BackpackOrLogStrm = &USBSerial;
#else
    BackpackOrLogStrm = &Serial;
#endif
#else
    BackpackOrLogStrm = new NullStream();
#endif
}

#if defined(PLATFORM_ESP32)
static void serial1Shutdown()
{
    if(serial1IO != nullptr)
    {
        Serial1.end();
        delete serial1IO;
        serial1IO = nullptr;
    }
}

static void setupSerial1()
{
    //
    // init secondary serial and protocol
    //
    int8_t serial1RXpin = GPIO_PIN_SERIAL1_RX;

    if (serial1RXpin == UNDEF_PIN)
    {
        for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
        {
            if (config.GetPwmChannel(ch)->val.mode == somSerial1RX)
                serial1RXpin = GPIO_PIN_PWM_OUTPUTS[ch];
        }
    }

    int8_t serial1TXpin = GPIO_PIN_SERIAL1_TX;

    if (serial1TXpin == UNDEF_PIN)
    {
        for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
        {
            if (config.GetPwmChannel(ch)->val.mode == somSerial1TX)
                serial1TXpin = GPIO_PIN_PWM_OUTPUTS[ch];
        }
    }

    switch(config.GetSerial1Protocol())
    {
        case PROTOCOL_SERIAL1_OFF:
            break;
        case PROTOCOL_SERIAL1_CRSF:
            Serial1.begin(firmwareOptions.uart_baud, SERIAL_8N1, serial1RXpin, serial1TXpin, false);
            serial1IO = new SerialCRSF(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
        case PROTOCOL_SERIAL1_INVERTED_CRSF:
            Serial1.begin(firmwareOptions.uart_baud, SERIAL_8N1, serial1RXpin, serial1TXpin, true);
            serial1IO = new SerialCRSF(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
        case PROTOCOL_SERIAL1_SBUS:
        case PROTOCOL_SERIAL1_DJI_RS_PRO:
            Serial1.begin(100000, SERIAL_8E2, UNDEF_PIN, serial1TXpin, true);
            serial1IO = new SerialSBUS(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
        case PROTOCOL_SERIAL1_INVERTED_SBUS:
            Serial1.begin(100000, SERIAL_8E2, UNDEF_PIN, serial1TXpin, false);
            serial1IO = new SerialSBUS(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
        case PROTOCOL_SERIAL1_SUMD:
            Serial1.begin(115200, SERIAL_8N1, UNDEF_PIN, serial1TXpin, false);
            serial1IO = new SerialSUMD(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
        case PROTOCOL_SERIAL1_HOTT_TLM:
            Serial1.begin(19200, SERIAL_8N2, serial1RXpin, serial1TXpin, false);
            serial1IO = new SerialHoTT_TLM(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX, serial1TXpin);
            break;
        case PROTOCOL_SERIAL1_TRAMP:
            Serial1.begin(9600, SERIAL_8N1, UNDEF_PIN, serial1TXpin, false);
            serial1IO = new SerialTramp(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX, serial1TXpin);
            break;
        case PROTOCOL_SERIAL1_SMARTAUDIO:
            Serial1.begin(4800, SERIAL_8N2, UNDEF_PIN, serial1TXpin, false);
            serial1IO = new SerialSmartAudio(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX, serial1TXpin);
            break;
        case PROTOCOL_SERIAL1_MSP_DISPLAYPORT:
            Serial1.begin(115200, SERIAL_8N1, UNDEF_PIN, serial1TXpin, false);
            serial1IO = new SerialDisplayport(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
        case PROTOCOL_SERIAL1_GPS:
            // Without an RX pin there is nothing to listen to, and without a TX pin (or with it
            // shared with RX) the GPS can be read but not configured
            if (serial1RXpin != UNDEF_PIN)
            {
                Serial1.begin(115200, SERIAL_8N1, serial1RXpin, serial1TXpin, false);
                serial1IO = new SerialGPS(SERIAL1_PROTOCOL_TX, serial1TXpin == serial1RXpin ? UNDEF_PIN : serial1TXpin);
            }
            break;
        case PROTOCOL_SERIAL1_SCORPION_TLM:
            Serial1.begin(38400, SERIAL_8N1, serial1RXpin, serial1TXpin, false);
            serial1IO = new SerialScorpion_TLM(SERIAL1_PROTOCOL_TX, SERIAL1_PROTOCOL_RX);
            break;
    }
}

void reconfigureSerial1()
{
    serial1Shutdown();
    setupSerial1();
}
#else
    void setupSerial1() {};
    void reconfigureSerial1() {};
#endif

static void serialShutdown()
{
    BackpackOrLogStrm = new NullStream();
    if(serialIO != nullptr)
    {
        Serial.end();
        delete serialIO;
        serialIO = nullptr;
        serialMavlink = nullptr;
    }
}

void reconfigureSerial()
{
    serialShutdown();
    setupSerial();
}

static void setupConfigAndPocCheck()
{
    eeprom.Begin();
    config.SetStorageProvider(&eeprom); // Pass pointer to the Config class for access to storage
    config.Load();

    // If bound, track number of plug/unplug cycles to go to binding mode in eeprom
    if (config.GetIsBound() && config.GetPowerOnCounter() < 3)
    {
        config.SetPowerOnCounter(config.GetPowerOnCounter() + 1);
        config.Commit();
    }

    // Set a deferred function to clear the power on counter if the RX has been running for more than 2s
    deferExecutionMillis(2000, []() {
        if (connectionState != connected && config.GetPowerOnCounter() != 0)
        {
            config.SetPowerOnCounter(0);
            config.Commit();
        }
    });
}

static void setupTarget()
{
    if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_ANT_CTRL, OUTPUT);
        digitalWrite(GPIO_PIN_ANT_CTRL, LOW);
    }
    if (GPIO_PIN_ANT_GROUP != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_ANT_GROUP, OUTPUT);
        digitalWrite(GPIO_PIN_ANT_GROUP, LOW);
    }

    setupTargetCommon();
}

static void setupBindingFromConfig()
{
    // VolatileBind's only function is to prevent loading the stored UID into RAM
    // which makes the RX boot into bind mode every time
    if (config.GetIsBound())
    {
        memcpy(UID, config.GetUID(), UID_LEN);
    }

    DBGLN("UID=(%u, %u, %u, %u, %u, %u) ModelId=%u",
        UID[0], UID[1], UID[2], UID[3], UID[4], UID[5], config.GetModelId());

    OtaUpdateCrcInitFromUid();
}

static void setupRadio()
{
    ChannelDataReset();

    Radio.currFreq = FHSSgetInitialFreq();
#if defined(RADIO_SX127X)
    //Radio.currSyncWord = UID[3];
    bool init_success = Radio.Begin();
#elif defined(RADIO_SX128X)
    bool init_success = Radio.Begin();
#elif defined(RADIO_LR1121)
    bool init_success = Radio.Begin(FHSSgetMinimumFreq(), FHSSgetMaximumFreq());
#elif defined(RADIO_LR2021)
    bool init_success = Radio.Begin(FHSSconfig->freq_center, FHSSconfigDualBand->freq_center);
#endif
    POWERMGNT::init();
    if (!init_success)
    {
        DBGLN("Failed to detect RF chipset!!!");
        setConnectionState(radioFailed);
        return;
    }

    DynamicPower_UpdateRx(true);  // Call before SetRFLinkRate(). The LR1121 Radio lib can now set the correct output power in Config().

    Radio.RXdoneCallback = &RXdoneISR;
    Radio.TXdoneCallback = &TXdoneISR;

    scanIndex = config.GetRateInitialIdx();
    for (int i=0 ; i<RATE_MAX ; i++)
    {
        if (isSupportedRFRate(scanIndex))
        {
            break;
        }
        scanIndex = (scanIndex + 1) % RATE_MAX;
    }
#if defined(MLINK)
    if (config.GetSerialProtocol() == PROTOCOL_MAVLINK && mlinkRendezvousRate() != 0xFF)
        scanIndex = mlinkRendezvousRate(); // start where the TX starts
#endif
    SetRFLinkRate(scanIndex, false);
    // Start slow on the selected rate to give it the best chance
    // to connect before beginning rate cycling
    RFmodeCycleMultiplier = RFmodeCycleMultiplierSlow / 2;
}

static void updateTelemetryBurst()
{
    if (telemBurstValid)
        return;
    telemBurstValid = true;

    uint16_t hz = 1000000 / ExpressLRS_currAirRate_Modparams->interval;
    telemetryBurstMax = TLMBurstMaxForRateRatio(hz, ExpressLRS_currTlmDenom);

    // Notify the sender to adjust its expected throughput
    DataDlSender.UpdateTelemetryRate(hz, ExpressLRS_currTlmDenom, telemetryBurstMax);
}

/* If not connected will rotate through the RF modes looking for sync
 * and blink LED
 */
static void cycleRfMode(unsigned long now)
{
    if (connectionState == connected || connectionState == wifiUpdate || InBindingMode)
        return;

#if defined(MLINK)
    // a MAVLink RX does not search: it waits on the rendezvous rung, where the TX comes after its grace period
    if (config.GetSerialProtocol() == PROTOCOL_MAVLINK && mlinkRendezvousRate() != 0xFF)
    {
        const uint8_t rdv = mlinkRendezvousRate();
        if (connectionState == disconnected && ExpressLRS_currAirRate_Modparams->index != rdv)
        {
            SetRFLinkRate(rdv, false);
            Radio.RXnb();
            LastSyncPacket = now;
            RFmodeLastCycled = now;
        }
        return;
    }
#endif
    // Actually cycle the RF mode if not LOCK_ON_FIRST_CONNECTION
    uint32_t cycleMult = RFmodeCycleMultiplier;
#if defined(MLINK)
    // MLINK: the TX goes back to its start rate 1.5 s after a loss, so lingering 10 cycles on the rate we lost (132 s
    // at M150) only delays the rendezvous
    if (OtaIsMlink && cycleMult > 2)
        cycleMult = 2;
#endif
    if (LockRFmode == false && (now - RFmodeLastCycled) > (cycleInterval * cycleMult))
    {
        RFmodeLastCycled = now;
        LastSyncPacket = now;           // reset this variable
        // Display the current air rate to the user as an indicator something is happening
        SetRFLinkRate(scanIndex % RATE_MAX, false); // switch between rates
        LQCalc.reset100();
        LQCalcDVDA.reset100();
        scanIndex++;
        Radio.RXnb();
        DBGLN("%u", ExpressLRS_currAirRate_Modparams->interval);

        // Skip unsupported modes for hardware with only a single LR1121 or with a single RF path
        // (MLINK: a MAVLink RX only scans the MLINK rates, every other RX only the others)
        uint8_t tried = 0;
        while (tried++ < RATE_MAX && (!isSupportedRFRate(scanIndex % RATE_MAX)
#if defined(MLINK)
               || ((config.GetSerialProtocol() == PROTOCOL_MAVLINK) != isMlinkRate(scanIndex % RATE_MAX))
#endif
               ))
        {
            DBGLN("Skip %u", get_elrs_airRateConfig(scanIndex % RATE_MAX)->interval);
            scanIndex++;
        }

        // Switch to FAST_SYNC if not already in it (won't be if was just connected)
        RFmodeCycleMultiplier = 1;
    } // if time to switch RF mode
}

static void EnterBindingMode()
{
    if (InBindingMode)
    {
        DBGLN("Already in binding mode");
        return;
    }

    // never enter binding mode if binding is supposed to only be administered through the web UI
    if (config.GetBindStorage() == BINDSTORAGE_ADMINISTERED) {
        return;
    }

    // Any method of entering bind resets a loan
    // Model can be reloaned immediately by binding now
    config.ReturnLoan();
    config.Commit();

    // Binding uses 50Hz, and InvertIQ
    OtaCrcInitializer = OTA_VERSION_ID;
    OtaNonce = 0;
    InBindingMode = true;

    // Start attempting to bind
    // Lock the RF rate and freq while binding
    SetRFLinkRate(enumRatetoIndexSafe(RATE_BINDING), true);

    // If the Radio Params (including InvertIQ) parameter changed, need to restart RX to take effect
    Radio.RXnb();

    DBGLN("Entered binding mode at freq = %d", Radio.currFreq);
    devicesTriggerEvent(EVENT_ENTER_BIND_MODE);
}

static void ExitBindingMode()
{
    if (!InBindingMode)
    {
        DBGLN("Not in binding mode");
        return;
    }

    DataUlReceiver.ResetState();

    // Prevent any new packets from coming in
    Radio.SetTxIdleMode();
    // Write the values to eeprom
    config.Commit();

    OtaUpdateCrcInitFromUid();
    FHSSrandomiseFHSSsequence(OtaGetUidSeed());

    webserverPreventAutoStart = true;

    // Force RF cycling to start at the beginning immediately
    scanIndex = RATE_MAX;
    RFmodeLastCycled = 0;
    LockRFmode = false;
    BENCH_LOST(1);
    LostConnection(false);

    // Do this last as LostConnection() will wait for a tock that never comes
    // if we're in binding mode
    InBindingMode = false;
    DBGLN("Exiting binding mode");
    devicesTriggerEvent(EVENT_EXIT_BIND_MODE);
}

static void updateBindingMode(unsigned long now)
{
#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
    static uint32_t BindingRateChangeMs;
    constexpr uint32_t BindingRateChangeCyclePeriodMs = 125U;
#endif

    // Exit binding mode if the config has been modified, indicating UID has been set
    if (InBindingMode && config.IsModified())
    {
        ExitBindingMode();
    }

#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
    // Change frequency domains every 500ms.  This will allow single LR1121 receivers to receive bind packets from SX12XX Tx modules.
    else if (InBindingMode && (now - BindingRateChangeMs) > BindingRateChangeCyclePeriodMs)
    {
        BindingRateChangeMs = now;
        if (ExpressLRS_currAirRate_Modparams->enum_rate == RATE_DUALBAND_BINDING)
        {
            SetRFLinkRate(enumRatetoIndexSafe(RATE_BINDING), true);
        }
        else
        {
            SetRFLinkRate(enumRatetoIndexSafe(RATE_DUALBAND_BINDING), true);
        }

        Radio.RXnb();
    }
#endif

    // If the power on counter is >=3, enter binding, the counter will be reset after 2s
    else if (!InBindingMode && config.GetPowerOnCounter() >= 3)
    {
        // Never enter wifi if forced to binding mode
        webserverPreventAutoStart = true;
        DBGLN("Power on counter >=3, enter binding mode");
        EnterBindingMode();
    }

    // If the eeprom is indicating that we're not bound, enter binding
    else if (!OtaUidIsBound(UID) && !InBindingMode)
    {
        DBGLN("RX has not been bound, enter binding mode");
        EnterBindingMode();
    }

    else if (BindingModeRequest)
    {
        DBGLN("Connected request to enter binding mode");
        BindingModeRequest = false;
        if (connectionState == connected)
        {
            BENCH_LOST(2);
            LostConnection(false);
            // Skip entering bind mode if on loan. This comes from an OTA request
            // and the model is assumed to be inaccessible, do not want the receiver
            // sitting in a field ready to be bound to anyone within 10km
            if (config.IsOnLoan())
            {
                DBGLN("Model was on loan, becoming inert");
                config.ReturnLoan();
                config.Commit(); // prevents CheckConfigChangePending() re-enabling radio
                Radio.End();
                // Enter a completely invalid state for a receiver, to prevent wifi or radio enabling
                setConnectionState(noCrossfire);
                return;
            }
            // if the InitRate config item was changed by LostConnection
            // save the config before entering bind, as the modified config
            // will immediately boot it out of bind mode
            config.Commit();
        }
        EnterBindingMode();
    }
}

void EnterBindingModeSafely()
{
    // Will not enter Binding mode if in the process of a passthrough update
    // or currently binding
    if (connectionState == serialUpdate || InBindingMode)
        return;

    // Never enter wifi mode after requesting to enter binding mode
    webserverPreventAutoStart = true;

    // If the radio and everything is shut down, better to reboot and boot to binding mode
    if (connectionState == wifiUpdate || connectionState == bleJoystick)
    {
        // Force 3-plug binding mode
        config.SetPowerOnCounter(3);
        config.Commit();
        ESP.restart();
        // Unreachable
    }

    // If connected, handle that in updateBindingMode()
    if (connectionState == connected)
    {
        BindingModeRequest = true;
        return;
    }

    EnterBindingMode();
}

static void checkSendLinkStatsToFc(uint32_t now)
{
    if (now - SendLinkStatstoFCintervalLastSent > SEND_LINK_STATS_TO_FC_INTERVAL)
    {
        if (connectionState == disconnected)
        {
            getRFlinkInfo();
        }

        if ((connectionState != disconnected && connectionHasModelMatch && teamraceHasModelMatch) ||
            connectionState == disconnected)
        {
            CRSF_MK_FRAME_T(crsfLinkStatistics_t) linkStatisticsFrame;
            crsfRouter.makeLinkStatisticsPacket(&linkStatisticsFrame.h);
            // the linkStats 'originates' from the OTA connector so we don't send it back there.
            crsfRouter.deliverMessage(&otaConnector, &linkStatisticsFrame.h);
        }
        SendLinkStatstoFCintervalLastSent = now;
    }
}

static void debugRcvrLinkstats()
{
#if defined(DEBUG_RCVR_LINKSTATS)
    if (debugRcvrLinkstatsPending)
    {
        debugRcvrLinkstatsPending = false;

        // Copy the data out of the ISR-updating bits ASAP
        // While YOLOing (const void *) away the volatile
        crsfLinkStatistics_t ls = *(crsfLinkStatistics_t *)((const void *)&linkStats);
        uint32_t packetCounter = debugRcvrLinkstatsPacketId;
        uint8_t fhss = debugRcvrLinkstatsFhssIdx;
        // actually the previous packet's offset since the update happens in tick, and this will
        // fire right after packet reception (a little before tock)
        int32_t pfd = PfdPrevRawOffset;

        // Use serial instead of DBG() because do not necessarily want all the debug in our logs
        char buf[50];
        snprintf(buf, sizeof(buf), "%u,%u,-%u,%u,%d,%u,%u,%d\r\n",
            packetCounter, ls.active_antenna,
            ls.active_antenna ? ls.uplink_RSSI_2 : ls.uplink_RSSI_1,
            ls.uplink_Link_quality, ls.uplink_SNR,
            ls.uplink_TX_Power, fhss, pfd);
        Serial.write(buf);
    }
#endif
}

static void debugRcvrSignalStats(uint32_t now)
{
#if defined(DEBUG_RCVR_SIGNAL_STATS)
    static uint32_t lastReport = 0;

    // log column header:  cnt1, rssi1, snr1, snr1_max, telem1, fail1, cnt2, rssi2, snr2, snr2_max, telem2, fail2, or, both
    if(now - lastReport >= 1000 && connectionState == connected)
    {
        for (int i = 0 ; i < (isDualRadio()?2:1) ; i++)
        {
            DBG("%d\t%f\t%f\t%f\t%d\t%d\t",
                Radio.rxSignalStats[i].irq_count,
                (Radio.rxSignalStats[i].irq_count==0) ? 0 : double(Radio.rxSignalStats[i].rssi_sum)/Radio.rxSignalStats[i].irq_count,
                (Radio.rxSignalStats[i].irq_count==0) ? 0 : double(Radio.rxSignalStats[i].snr_sum)/Radio.rxSignalStats[i].irq_count/RADIO_SNR_SCALE,
                float(Radio.rxSignalStats[i].snr_max)/RADIO_SNR_SCALE,
                Radio.rxSignalStats[i].telem_count,
                Radio.rxSignalStats[i].fail_count);

                Radio.rxSignalStats[i].irq_count = 0;
                Radio.rxSignalStats[i].snr_sum = 0;
                Radio.rxSignalStats[i].rssi_sum = 0;
                Radio.rxSignalStats[i].snr_max = INT8_MIN;
                Radio.rxSignalStats[i].telem_count = 0;
                Radio.rxSignalStats[i].fail_count = 0;
        }
        if (isDualRadio())
        {
            DBGLN("%d\t%d", Radio.irq_count_or, Radio.irq_count_both);
        }
        else
        {
            DBGLN("");
        }
        Radio.irq_count_or = 0;
        Radio.irq_count_both = 0;

        lastReport = now;
    }
#endif
}

static void updateSwitchMode()
{
    // Negative value means waiting for confirm of the new switch mode while connected
    if (SwitchModePending <= 0)
        return;

    OtaUpdateSerializers((OtaSwitchMode_e)(SwitchModePending - 1), ExpressLRS_currAirRate_Modparams->PayloadLength);
    ChannelDataReset();
    OtaResetChannelDataComplete();
    SwitchModePending = 0;
}

static void CheckConfigChangePending()
{
    if (config.IsModified() && !InBindingMode && connectionState < NO_CONFIG_SAVE_STATES)
    {
        BENCH_LOST(3);
        LostConnection(false);
        uint32_t changes = config.Commit();
        devicesTriggerEvent(changes);
        LbtEnableIfRequired();
        Radio.RXnb();
    }
}

#if defined(PLATFORM_ESP8266)
// Called from core's user_rf_pre_init() function (which is called by SDK) before setup()
RF_PRE_INIT()
{
    // Set whether the chip will do RF calibration or not when power up.
    // I believe the Arduino core fakes this (byte 114 of phy_init_data.bin)
    // to be 1, but the TX power calibration can pull over 300mA which can
    // lock up receivers built with a underspeced LDO (such as the EP2 "SDG")
    // Option 2 is just VDD33 measurement
    #if defined(RF_CAL_MODE)
    system_phy_set_powerup_option(RF_CAL_MODE);
    #else
    system_phy_set_powerup_option(2);
    #endif
}
#endif

void resetConfigAndReboot()
{
    config.SetDefaults(true);
    // Prevent WDT from rebooting too early if
    // all this flash write is taking too long
    yield();
    // Remove options.json and hardware.json
    LittleFS.format();
    yield();
    LittleFS.begin();
    options_SetTrueDefaults();

    ESP.restart();
}

void setup()
{
    if (!options_init())
    {
        // In the failure case we set the logging to the null logger so nothing crashes
        // if it decides to log something
        BackpackOrLogStrm = new NullStream();

        // Register the WiFi with the framework
        static device_affinity_t wifi_device[] = {
            {&WIFI_device, 1}
        };
        devicesRegister(wifi_device, ARRAY_SIZE(wifi_device));
        devicesInit();

        setConnectionState(hardwareUndefined);
    }
    else
    {
#if defined(PLATFORM_ESP32)
        // arduino-espressif32 HardwareSerial's constructor for UART0 saves and attaches to GPIO 1 and 3, which
        // will reset any other use of them when begin() is actually called for UART0 by CRSFHandset/SerialIO.
        // Calling end() here, will call _uartDetachPins() on the underlying UART implementation so they won't
        // be saved later (fixed upstream, coming someday)
        Serial.end();
#endif

        // default to CRSF protocol and the compiled baud rate
        serialBaud = firmwareOptions.uart_baud;

        // pre-initialise serial must be done before anything as some libs write
        // to the serial port and they'll block if the buffer fills
        #if defined(DEBUG_LOG)
        Serial.begin(serialBaud);
        BackpackOrLogStrm = &Serial;
        #else
        BackpackOrLogStrm = new NullStream();
        #endif

        // Init EEPROM and load config, checking powerup count
        setupConfigAndPocCheck();
        setupTarget();
        // If serial is not already defined, then see if there is serial pin configured in the PWM configuration
        if (OPT_HAS_SERVO_OUTPUT && GPIO_PIN_RCSIGNAL_RX == UNDEF_PIN && GPIO_PIN_RCSIGNAL_TX == UNDEF_PIN)
        {
            for (int i = 0 ; i < GPIO_PIN_PWM_OUTPUTS_COUNT ; i++)
            {
                eServoOutputMode pinMode = (eServoOutputMode)config.GetPwmChannel(i)->val.mode;
                if (pinMode == somSerial)
                {
                    pwmSerialDefined = true;
                    break;
                }
            }
        }
        crsfRouter.addEndpoint(&crsfReceiver);
        crsfRouter.addConnector(&otaConnector);
        setupSerial();
        setupSerial1();

        devicesRegister(ui_devices, ARRAY_SIZE(ui_devices));
        devicesInit();

        setupBindingFromConfig();

        FHSSrandomiseFHSSsequence(OtaGetUidSeed());

        setupRadio();

        if (connectionState != radioFailed)
        {
            // RFnoiseFloor = MeasureNoiseFloor(); //TODO move MeasureNoiseFloor to driver libs
            // DBGLN("RF noise floor: %d dBm", RFnoiseFloor);

            DataUlReceiver.SetDataToReceive(DataUlBuffer, ELRS_DATA_UL_BUFFER);
            Radio.RXnb();
            hwTimer::init(HWtimerCallbackTick, HWtimerCallbackTock);
        }
    }

    registerButtonFunction(ACTION_BIND, EnterBindingModeSafely);
    registerButtonFunction(ACTION_RESET_REBOOT, resetConfigAndReboot);

    devicesStart();

    // setup() eats up some of this time, which can cause the first mode connection to fail.
    // Resetting the time here give the first mode a better chance of connection.
    RFmodeLastCycled = millis();
}

#if defined(PLATFORM_ESP32_C3)
void main_loop()
#else
void loop()
#endif
{
    unsigned long now = millis();

#if defined(BENCH_STATS)
    {
        static uint32_t benchLast;
        if (now - benchLast >= 1000
#if defined(MLINK)
            && (!MlinkSerialInFrame() || now - benchLast >= 1100)
#endif
        )
        {
            benchLast = now;
            SERIAL_PROTOCOL_TX.printf("#RX t=%lu cs=%d rate=%u lq=%u rssi=%d snr=%d proto=%u tlm=%u\n", now, (int)connectionState,
                (unsigned)ExpressLRS_currAirRate_Modparams->index, linkStats.uplink_Link_quality, linkStats.uplink_RSSI_1,
                linkStats.uplink_SNR, (unsigned)config.GetSerialProtocol(), (unsigned)ExpressLRS_currTlmDenom);
            SERIAL_PROTOCOL_TX.printf("#RXF reg=%u hz=%u\n#RXD mlinkOk=%u stdOk=%u crcFail=%u hwFail=%u lastLen=%u pfd=%d fc=%d fc2=%d\n", (unsigned)Radio.currFreq, (unsigned)(Radio.currFreq * FREQ_STEP), (unsigned)benchRxMlinkOk,
                (unsigned)benchRxStdOk, (unsigned)benchRxCrcFail, (unsigned)benchRxHwFail, (unsigned)benchRxLastLen, (int)PfdPrevRawOffset, (int)FreqCorrection, (int)FreqCorrection_2);
            SERIAL_PROTOCOL_TX.printf("#RXA rssi1=%d rssi2=%d ant=%u\n", (int)(int8_t)linkStats.uplink_RSSI_1, (int)(int8_t)linkStats.uplink_RSSI_2, (unsigned)linkStats.active_antenna);
#if defined(MLINK)
            if (mlinkEp)
                SERIAL_PROTOCOL_TX.printf("#RXM fIn=%u fOut=%u fBad=%u strIn=%u strSent=%u sup=%u relIn=%u relOut=%u seg=%u retx=%u pTx=%u pRx=%u dMiss=%u relDropFull=%u txCum=%u rxCum=%u rxBm=%04x nextSeq=%u dup=%u\n", mlinkEp->st.framesIn, mlinkEp->st.framesOut, mlinkEp->st.framesBad, mlinkEp->st.strIn, mlinkEp->st.strSent, mlinkEp->st.strSuperseded, mlinkEp->st.relBytesIn, mlinkEp->st.relBytesOut, mlinkEp->st.segSent, mlinkEp->st.segRetx, mlinkEp->st.pktTx, mlinkEp->st.pktRx, mlinkEp->st.deltaMiss, mlinkEp->st.relDropFull, mlinkEp->st.dbgTxCum, mlinkEp->st.dbgRxCum, mlinkEp->st.dbgRxBm, mlinkEp->st.dbgNextSeq, mlinkEp->st.segDupRx);
            if (mlinkEp) SERIAL_PROTOCOL_TX.printf("#RXZ fullRx=%u deltaRx=%u miss=%u lastMiss=%08x ackBitsRx=%u resets=%u sess=%02x peer=%02x acked=%u sres=%u\n", (unsigned)mlinkEp->st.dbgFullRx, (unsigned)mlinkEp->st.dbgDeltaRx, (unsigned)mlinkEp->st.deltaMiss, (unsigned)mlinkEp->st.dbgMissInfo, (unsigned)mlinkEp->st.dbgAckBits, (unsigned)mlinkEp->st.deltaResets, (unsigned)mlinkEp->sessMine(), (unsigned)mlinkEp->sessPeer(), (unsigned)mlinkEp->sessIsAcked(), (unsigned)mlinkEp->sessResets);
            { const MlinkSwStats w = MlinkSwitchStats(); SERIAL_PROTOCOL_TX.printf("#RXW sched=%u ign=%u appl=%u pend=%d pn=%u nonce=%u\n", (unsigned)w.sched, (unsigned)w.ignored, (unsigned)w.applied, (int)w.pendRate, (unsigned)w.pendNonce, (unsigned)(OtaNonce & 0xFF)); }
            { SERIAL_PROTOCOL_TX.printf("#RXC c0 n=%u start=%u dur=%u len=%u c1 n=%u start=%u dur=%u len=%u c2 n=%u start=%u dur=%u len=%u c3 n=%u start=%u dur=%u len=%u\n", (unsigned)benchC4N[0], (unsigned)(benchC4N[0] ? benchC4Start[0] / benchC4N[0] : 0), (unsigned)(benchC4N[0] ? benchC4Dur[0] / benchC4N[0] : 0), (unsigned)(benchC4N[0] ? benchC4Len[0] / benchC4N[0] : 0), (unsigned)benchC4N[1], (unsigned)(benchC4N[1] ? benchC4Start[1] / benchC4N[1] : 0), (unsigned)(benchC4N[1] ? benchC4Dur[1] / benchC4N[1] : 0), (unsigned)(benchC4N[1] ? benchC4Len[1] / benchC4N[1] : 0), (unsigned)benchC4N[2], (unsigned)(benchC4N[2] ? benchC4Start[2] / benchC4N[2] : 0), (unsigned)(benchC4N[2] ? benchC4Dur[2] / benchC4N[2] : 0), (unsigned)(benchC4N[2] ? benchC4Len[2] / benchC4N[2] : 0), (unsigned)benchC4N[3], (unsigned)(benchC4N[3] ? benchC4Start[3] / benchC4N[3] : 0), (unsigned)(benchC4N[3] ? benchC4Dur[3] / benchC4N[3] : 0), (unsigned)(benchC4N[3] ? benchC4Len[3] / benchC4N[3] : 0)); }
            { SERIAL_PROTOCOL_TX.printf("#RXT ok n=%u avg=%u min=%u max=%u r2=%u | miss n=%u avg=%u min=%u max=%u r2=%u | done ok n=%u max=%u late=%u miss n=%u max=%u late=%u\n", (unsigned)benchTkN[0], (unsigned)(benchTkN[0] ? benchTkSum[0] / benchTkN[0] : 0), (unsigned)benchTkMin[0], (unsigned)benchTkMax[0], (unsigned)benchTkR2[0], (unsigned)benchTkN[1], (unsigned)(benchTkN[1] ? benchTkSum[1] / benchTkN[1] : 0), (unsigned)benchTkMin[1], (unsigned)benchTkMax[1], (unsigned)benchTkR2[1], (unsigned)benchDoneN[0], (unsigned)benchDoneMax[0], (unsigned)benchDoneLate[0], (unsigned)benchDoneN[1], (unsigned)benchDoneMax[1], (unsigned)benchDoneLate[1]); }
            { SERIAL_PROTOCOL_TX.printf("#RXS nonce=%u (rx %u tx %u) fhss=%u (rx %u tx %u) mm=%u in=%u uid=%u rate=%u tent=%u lastRate=%u lastCs=%u lost=%u,%u,%u,%u,%u,%u,%u last=%u\n", (unsigned)benchSyncNonce, (unsigned)benchSyncNonceRx, (unsigned)benchSyncNonceTx, (unsigned)benchSyncFhss, (unsigned)benchSyncFhssRx, (unsigned)benchSyncFhssTx, (unsigned)benchSyncMm, (unsigned)benchSyncIn, (unsigned)benchSyncUid, (unsigned)benchSyncRate, (unsigned)benchSyncTent, (unsigned)benchSyncLastRate, (unsigned)benchSyncLastState, (unsigned)benchLost[1], (unsigned)benchLost[2], (unsigned)benchLost[3], (unsigned)benchLost[4], (unsigned)benchLost[5], (unsigned)benchLost[6], (unsigned)benchLost[7], (unsigned)benchLostLast); }
            { const MlinkMrStats m = MlinkMrStatsGet(); SERIAL_PROTOCOL_TX.printf("#MR mode=%u req=%u txB=%u rxB=%u gem=%u\n", (unsigned)m.mode, (unsigned)m.requested, (unsigned)m.txB, (unsigned)m.rxB, (unsigned)(geminiMode)); }
            { const MlinkPcrStats p = MlinkPcrStatsGet(); SERIAL_PROTOCOL_TX.printf("#RXP txPlain=%u txLi=%u rxPlain=%u rxLi=%u toLi=%u lp=%u ll=%u li=%d probe=%u rxB=%u fbL=%u sM=%u slotA=%u slotD=%u rcvA=%u rcvD=%u cls=%u,%u,%u,%u,%u,%u,%u,%u txDone=%u txCalls=%u txTo=%u fromRx=%u fromFs=%u fromStby=%u\n", (unsigned)p.txPlain, (unsigned)p.txLi, (unsigned)p.rxPlain, (unsigned)p.rxLi, (unsigned)p.toLi, (unsigned)p.lossPlainPm, (unsigned)p.lossLiPm, (int)p.li, (unsigned)p.probeMs, (unsigned)p.rxBytes, (unsigned)p.fbLost, (unsigned)p.sentMiss, (unsigned)benchDlSlot[0], (unsigned)benchDlSlot[1], (unsigned)benchDlSlot[2], (unsigned)benchDlSlot[3], (unsigned)benchDlCls[0], (unsigned)benchDlCls[1], (unsigned)benchDlCls[2], (unsigned)benchDlCls[3], (unsigned)benchDlCls[4], (unsigned)benchDlCls[5], (unsigned)benchDlCls[6], (unsigned)benchDlCls[7], (unsigned)benchRxTxDone, BENCH_RADIO_TX_COUNTERS); }
#endif
            SERIAL_PROTOCOL_TX.printf("#RXH irq=%u early=%u len/8: %u %u %u %u %u %u %u %u %u nonce=%u fhss=%u\n", (unsigned)benchRxIrq, (unsigned)benchRxEarly,
                (unsigned)benchRxLenHist[0], (unsigned)benchRxLenHist[1], (unsigned)benchRxLenHist[2], (unsigned)benchRxLenHist[3],
                (unsigned)benchRxLenHist[4], (unsigned)benchRxLenHist[5], (unsigned)benchRxLenHist[6], (unsigned)benchRxLenHist[7],
                (unsigned)benchRxLenHist[8], (unsigned)OtaNonce, (unsigned)FHSSgetCurrIndex());
        }
    }
#endif

    if (DataUlReceiver.HasFinishedData())
    {
        DataUlReceiveComplete();
    }

    devicesUpdate(now);

    // read and process any data from serial ports, send any queued non-RC data
    handleSerialIO();

    checkRebootTime(now);

    CheckConfigChangePending();
    executeDeferredFunction(micros());

    if (connectionState > MODE_STATES)
    {
        return;
    }

#if defined(MLINK)
    const uint32_t swSeq = mlinkSwitchSeq;
    bool forcedRateChange = !(swSeq & 1) && ExpressLRS_currAirRate_Modparams->index != ExpressLRS_nextAirRateIndex;
    forcedRateChange = forcedRateChange && swSeq == mlinkSwitchSeq; // a seamless switch ran in between: not forced
#else
    const bool forcedRateChange = ExpressLRS_currAirRate_Modparams->index != ExpressLRS_nextAirRateIndex;
#endif
    if ((connectionState != disconnected) && forcedRateChange) // forced change
    {
        DBGLN("Req air rate change %u->%u", ExpressLRS_currAirRate_Modparams->index, ExpressLRS_nextAirRateIndex);
        BENCH_LOST(4);
        LostConnection(true);
        LastSyncPacket = now;           // reset this variable to stop rf mode switching and add extra time
        RFmodeLastCycled = now;         // reset this variable to stop rf mode switching and add extra time
    }

#if defined(MLINK) && defined(Regulatory_Domain_EU_CE_2400)
    {
        static uint8_t lbtRate = 0xFF;
        if (OtaIsMlink && ExpressLRS_currAirRate_Modparams->index != lbtRate)
        {
            lbtRate = ExpressLRS_currAirRate_Modparams->index;
            LbtEnableIfRequired();
        }
    }
#endif

    uint32_t rxLockTimeoutMs = ExpressLRS_currAirRate_RFperfParams->RxLockTimeoutMs;
#if defined(MLINK)
    // the next SYNC only comes with the next pass over the sync channel (12 s at M150): wait at least one FHSS cycle
    if (OtaIsMlink && rxLockTimeoutMs < cycleInterval + 1000)
        rxLockTimeoutMs = cycleInterval + 1000;
#endif
#if defined(MLINK)
    // tentative but nothing heard for 2 s: the TX went back to its sync start (it re-arms while it hears nobody), so
    // this lock is dead. Park on the sync channel again rather than wait out the full lock timeout.
    // signed: both stamps are written by the radio ISR and can be newer than this loop's `now` (unsigned, a packet
    // landing after `now` was read looks 49 days old and aborts a lock that is fine)
    if (OtaIsMlink && connectionState == tentative && (int32_t)(now - LastValidPacket) > 2000 &&
        (int32_t)(now - LastSyncPacket) > 2000)
        rxLockTimeoutMs = 0;
#endif
    // signed for the same reason (a SYNC from the ISR after `now` was read made this abort at once)
    if (connectionState == tentative && ((int32_t)(now - LastSyncPacket) > (int32_t)rxLockTimeoutMs))
    {
        DBGLN("Bad sync, aborting");
        BENCH_LOST(5);
        LostConnection(true);
        RFmodeLastCycled = now;
        LastSyncPacket = now;
    }

    cycleRfMode(now);

    uint32_t localLastValidPacket = LastValidPacket; // Required to prevent race condition due to LastValidPacket getting updated from ISR
    if ((connectionState == connected) && ((int32_t)ExpressLRS_currAirRate_RFperfParams->DisconnectTimeoutMs < (int32_t)(now - localLastValidPacket))) // check if we lost conn.
    {
#if defined(MLINK)
        // rendezvous: past the grace period (this rung's DisconnectTimeoutMs) the TX meets us on the robust rung
        if (OtaIsMlink && mlinkRendezvousRate() != 0xFF)
            ExpressLRS_nextAirRateIndex = mlinkRendezvousRate();
#endif
        BENCH_LOST(6);
        LostConnection(true);
    }

    bool phaseOk = (abs(LPF_OffsetDx.value()) <= 10) && (LPF_Offset.value() < 100) && (LQCalc.getLQRaw() > minLqForChaos());
#if defined(MLINK)
    // MLINK: the stock test passes on 3 packets and a large negative offset (the filters start at 0): a falsely
    // connected RX sends downlinks from a misplaced tick. Ask for 10 packets and a small error both ways.
    // The stock limits (offset < 100 us, its drift <= 10) assume many short fixed-length packets. MLINK packets vary
    // in length (17-128 B) and the ToA model is off by up to ~1 symbol at SF8, so a locked M150 RX sees +-100 us of
    // packet-to-packet jitter: it passed only by luck and sat tentative until the TX re-armed. Use limits sized to
    // that jitter (still far inside the 300 us tock lead and the preamble).
    if (OtaIsMlink)
        phaseOk = abs(LPF_Offset.value()) < 500 && abs(LPF_OffsetDx.value()) <= 150 && abs(PfdPrevRawOffset) < 1000 &&
                  LQCalc.getLQRaw() >= 10 && LQCalc.getLQRaw() > minLqForChaos();
#endif
    if ((connectionState == tentative) && phaseOk) //detects when we are connected
    {
        GotConnection(now);
    }

    checkSendLinkStatsToFc(now);

    if ((RXtimerState == tim_tentative) && ((now - GotConnectionMillis) > ConsiderConnGoodMillis) && (abs(LPF_OffsetDx.value()) <= 5))
    {
        RXtimerState = tim_locked;
        DBGLN("Timer locked");
    }

    uint8_t nextPlayloadSize = 0;
#if defined(MLINK)
    if (OtaIsMlink)
    {
        // no stubborn data packets on MLINK: our CRSF to the TX side (Lua parameters, device info) rides the
        // reliable lane. Plain telemetry (link stats etc., type < DEVICE_PING) is already in the MLINK header.
        uint8_t cf[CRSF_MAX_PACKET_LEN];
        uint8_t cn;
        while (otaConnector.GetNextPayload(&cn, cf))
        {
            if (cf[CRSF_TELEMETRY_TYPE_INDEX] >= CRSF_FRAMETYPE_DEVICE_PING)
                MlinkCrsfSend(cf, cn);
        }
        while ((cn = MlinkCrsfRecv(cf, sizeof(cf))) > 0)
        {
            if (cn == 1 && cf[0] == MSP_ELRS_SET_RX_WIFI_MODE)
                deferExecutionMillis(500, []() { setWifiUpdateMode(); });
            else if (cn >= CRSF_FRAME_NOT_COUNTED_BYTES + 2 && cn == cf[CRSF_TELEMETRY_LENGTH_INDEX] + CRSF_FRAME_NOT_COUNTED_BYTES)
                crsfRouter.processMessage(&otaConnector, (crsf_header_t *)cf);
        }
    }
    else
#endif
    if (!DataDlSender.IsActive() && otaConnector.GetNextPayload(&nextPlayloadSize, DataDlBuffer))
    {
        DataDlSender.SetDataToTransmit(DataDlBuffer, nextPlayloadSize);
    }

    if (serialMavlink != nullptr && !DataDlSender.IsActive() && serialMavlink->GetNextPayload(&nextPlayloadSize, DataDlBuffer))
    {
        DataDlSender.SetDataToTransmit(DataDlBuffer, nextPlayloadSize);
    }

    updateTelemetryBurst();
    updateBindingMode(now);
    updateSwitchMode();
    checkGeminiMode();
    DynamicPower_UpdateRx(false);
    debugRcvrLinkstats();
    debugRcvrSignalStats(now);
}

#if defined(PLATFORM_ESP32_C3)
[[noreturn]] void loop()
{
    // We have to do this dodgy hack because on the C3 the Arduino main loop calls
    // a yield function (vTaskDelay) every 2 seconds, which causes us to lose connection!
    extern bool loopTaskWDTEnabled;
    for (;;) {
        if (loopTaskWDTEnabled) {
            esp_task_wdt_reset();
        }
        main_loop();
    }
}
#endif

struct bootloader {
    uint32_t key;
    uint32_t reset_type;
};

void reset_into_bootloader(void)
{
    SERIAL_PROTOCOL_TX.println((const char *)&target_name[4]);
    SERIAL_PROTOCOL_TX.flush();
#if defined(PLATFORM_ESP8266)
    delay(100);
    ESP.rebootIntoUartDownloadMode();
#elif defined(PLATFORM_ESP32)
    delay(100);
    setConnectionState(serialUpdate);
#endif
}
