#include "rxtx_common.h"

#include "CRSFHandset.h"
#include "CRSFParameters.h"
#include "dynpower.h"
#include "msp.h"
#include "msptypes.h"
#include "stubborn_receiver.h"
#include "stubborn_sender.h"

#include "devHandset.h"
#include "devADC.h"
#include "devLED.h"
#include "devTXLUA.h"
#include "devWIFI.h"
#include "devButton.h"
#include "devVTX.h"
#if defined(PLATFORM_ESP32)
#include "devBLE.h"
#include "devBackpack.h"
#if !defined(PLATFORM_ESP32_C3)
#include "devScreen.h"
#include "devGsensor.h"
#include "devThermal.h"
#include "devPDET.h"
#endif
#else
// Fake functions for 8285
void checkBackpackUpdate() {}
void feedUSB(const uint8_t *, const uint16_t) {}
void sendCRSFTelemetryToBackpack(uint8_t *) {}
void sendMAVLinkTelemetryToBackpack(uint8_t *) {}
#endif

#include "CRSFParser.h"
#include "CRSFRouter.h"
#include "MAVLink.h"
#if defined(MLINK)
#include "mlink_elrs.h"
#endif
#if defined(BENCH_STATS)
extern volatile uint32_t benchTxStartUs, benchTxLen;
#endif
#include "TXModuleEndpoint.h"
#include "TXOTAConnector.h"
#include "TXUSBConnector.h"

#if defined(PLATFORM_ESP8266)
#include <user_interface.h>
#endif

/// define some libs to use ///
MSP msp;
TxConfig config;
Stream *TxUSB;

// Variables / constants for Airport //
FIFO<AP_MAX_BUF_LEN> apInputBuffer;
FIFO<AP_MAX_BUF_LEN> apOutputBuffer;

#define UART_INPUT_BUF_LEN 1024
FIFO<UART_INPUT_BUF_LEN> uartInputBuffer;

uint8_t mavlinkSSBuffer[CRSF_MAX_PACKET_LEN]; // Buffer for current stubbon sender packet (mavlink only)

extern bool webserverPreventAutoStart;
//// MSP Data Handling ///////
bool NextPacketIsDataUl = false;  // if true the next packet will contain the uplink data (instead of channels)
char backpackVersion[32] = "";

////////////SYNC PACKET/////////
/// sync packet spamming on mode change vars ///
#define syncSpamAmount 3
#define syncSpamAmountAfterRateChange 10
volatile uint8_t syncSpamCounter = 0;
volatile uint8_t syncSpamCounterAfterRateChange = 0;
uint32_t rfModeLastChangedMS = 0;
uint32_t SyncPacketLastSent = 0;
static enum { stbIdle, stbRequested, stbBoosting } syncTelemBoostState = stbIdle;
////////////////////////////////////////////////

static uint32_t LastTLMpacketRecv_Ms = 0;
#if defined(MLINK)
// since-connect evidence for the auto-rate early phase: frames sent, slot-A downlinks received, and how many of
// those said the RX got our previous uplink
static volatile uint32_t mlinkFrames = 0, mlinkDlA = 0, mlinkAckGot = 0;
#endif
static uint32_t LinkStatsLastReported_Ms = 0;
static uint32_t RxDisconnected_Ms = 0;
static volatile bool commitInProgress = false;

LQCALC<100> LqTQly;
#if defined(BENCH_STATS)
volatile uint32_t benchRxdSet, benchRxdBusy, benchFrameMiss, benchFrames;
#endif

volatile bool busyTransmitting;
static volatile bool ModelUpdatePending;

uint8_t MSPDataPackage[5];
#define BindingSpamAmount 25
static uint8_t BindingSendCount;
bool RxWiFiReadyToSend = false;

static TxTlmRcvPhase_e TelemetryRcvPhase = ttrpTransmitting;
StubbornReceiver DataDlReceiver;
StubbornSender DataUlSender;
uint8_t CRSFinBuffer[CRSF_MAX_PACKET_LEN+1];

CRSFRouter crsfRouter;
TXModuleEndpoint crsfTransmitter;
TXOTAConnector otaConnector;
TXUSBConnector usbConnector;
CRSFParser crsfParser;

device_affinity_t ui_devices[] = {
  {&Handset_device, 1},
  {&LED_device, 0},
  {&RGB_device, 0},
  {&TXLUA_device, 1},
  {&ADC_device, 1},
  {&WIFI_device, 0},
  {&Button_device, 0},
#if defined(PLATFORM_ESP32)
  {&BLE_device, 0},
  {&Backpack_device, 0},
#if !defined(PLATFORM_ESP32_C3)
  {&Screen_device, 0},
  {&Gsensor_device, 0},
  {&Thermal_device, 0},
  {&PDET_device, 0},
#endif
#endif
  {&VTX_device, 0}
};

static bool diversityAntennaState = LOW;

#if defined(MLINK)
// MAVLink mode's multi-radio setting shares the model's antenna-mode field (both say what two radios do):
// Gemini <-> Redundancy, Ant 1 <-> Off, Ant 2 <-> Speed
uint8_t txMultiRadioMode()
{
  switch (config.GetAntennaMode())
  {
  case 1: return MLINK_MR_OFF;
  case 2: return MLINK_MR_SPEED;
  default: return MLINK_MR_REDUNDANCY;
  }
}
#endif

static bool ICACHE_RAM_ATTR inGeminiMode()
{
#if defined(MLINK)
    // MLINK has its own multi-radio selector (off / redundancy / speed): both of the latter use the second frequency
    if (OtaIsMlink)
        return isDualRadio() && MlinkMrMode() != MLINK_MR_OFF;
#endif
    return isDualRadio() && config.GetAntennaMode() == TX_RADIO_MODE_GEMINI;
}
#if defined(MLINK)
static inline uint32_t ICACHE_RAM_ATTR mlinkFreqReg(uint32_t reg)
{
#if defined(RADIO_SX128X)
  // At 1625 kHz BW, FHSS channel 0 (2400.4 MHz) extends 412 kHz below 2400.0 MHz; remap it to 2480.4 MHz
  // (2480.4 + 0.8125 = 2481.21 MHz < 2483.5 MHz), keeping 80 distinct in-band channels.
  constexpr uint32_t minReg = FREQ_HZ_TO_REG_VAL(2400800000);
  constexpr uint32_t shiftReg = FREQ_HZ_TO_REG_VAL(2480400000) - FREQ_HZ_TO_REG_VAL(2400400000);
  if (ExpressLRS_currAirRate_Modparams->bw == SX1280_LORA_BW_1600 && reg <= minReg)
    return reg + shiftReg;
#endif
  return reg;
}

static uint8_t mlinkSlotsGot = 0; // multi-radio speed: packet slots (A/B) received this frame
static volatile int16_t mlinkDnRssiQ = 0; // Q2 (4x dBm) 1/4 EWMA of best downlink RSSI; 0 = uninitialised
#endif

void switchDiversityAntennas()
{
  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    diversityAntennaState = !diversityAntennaState;
    digitalWrite(GPIO_PIN_ANT_CTRL, diversityAntennaState);
  }
}

#if defined(MLINK) && defined(BENCH_STATS)
// bench: a virtual path loss (COMMAND_LONG 31014) for the TX's auto-rate and dynamic power. The real link stays
// strong; the control loops see a modeled one instead:
//   uplink   = BENCH_UP_REF - path + (TX dBm - 10)     (the RX hears our power: 10 dB more TX power, 10 dB more RSSI)
//   downlink = BENCH_DN_REF - path + offset            (the RX's own power: ours doesn't move it)
// each with +-2 dB of jitter. The real RSSI can't be used: boards inches apart saturate the RX front end near -10 dBm,
// so 10 mW -> 100 mW barely moved it and a raise for a climb never showed up. SNR is what the modeled uplink gives
// over a ~-112 dBm noise floor (BW406, NF 6 dB), capped at the real SNR.
#define BENCH_UP_REF -11 // measured uplink RSSI at 10 mW on this bench
#define BENCH_DN_REF -17 // measured downlink RSSI (RX at its own power)
static volatile int16_t benchPathDb = 0;
static volatile int8_t benchDnOffDb = 0; // the downlink loses this much less (an RX running more power than the TX)
static volatile int8_t benchTxDbm = 10;  // current TX power, set from loop context (no flash tables in the ISR)
static uint32_t benchJitterRng = 0x9E3779B9;
// runs in the radio ISR: everything here must be in IRAM (an ISR that calls flash code crashes the moment it lands
// while the flash cache is off, e.g. during a config commit; the first version did, every ~25 s on the bench)
static inline int ICACHE_RAM_ATTR mlinkBenchClamp(int v, int lo, int hi)
{
  return v < lo ? lo : v > hi ? hi : v;
}
static int ICACHE_RAM_ATTR mlinkBenchJitter()
{
  benchJitterRng ^= benchJitterRng << 13; benchJitterRng ^= benchJitterRng >> 17; benchJitterRng ^= benchJitterRng << 5;
  return (int)(benchJitterRng % 5) - 2; // -2..+2 dB
}
static int8_t ICACHE_RAM_ATTR mlinkBenchModel(int8_t real, int level)
{
  return real == 0 ? 0 : (int8_t)mlinkBenchClamp(level + mlinkBenchJitter(), -127, -1); // 0 = no reading stays 0
}
static void ICACHE_RAM_ATTR mlinkBenchApplyPath(int8_t snrScaledReal)
{
  const int path = benchPathDb, dnOff = benchDnOffDb;
  if (!path)
    return;
  const int upLevel = BENCH_UP_REF - path + (benchTxDbm - 10);
  const int dnLevel = BENCH_DN_REF - path + dnOff;
  linkStats.uplink_RSSI_1 = mlinkBenchModel(linkStats.uplink_RSSI_1, upLevel);
  linkStats.uplink_RSSI_2 = mlinkBenchModel(linkStats.uplink_RSSI_2, upLevel);
  linkStats.downlink_RSSI_1 = mlinkBenchModel(linkStats.downlink_RSSI_1, dnLevel);
  linkStats.downlink_RSSI_2 = mlinkBenchModel(linkStats.downlink_RSSI_2, dnLevel);
  const int up = (int8_t)linkStats.uplink_RSSI_1;
  const int snrCap = mlinkBenchClamp(up + 112, -30, 30) * RADIO_SNR_SCALE; // integer: no float in an ISR
  const int snr = snrScaledReal < snrCap ? snrScaledReal : snrCap;
  linkStats.uplink_SNR = snr / RADIO_SNR_SCALE;
  DynamicPower_TelemetryUpdate((int8_t)snr);
}
#endif

void ICACHE_RAM_ATTR LinkStatsFromOta(OTA_LinkStats_s * const ls)
{
  int8_t snrScaled = ls->SNR;
  DynamicPower_TelemetryUpdate(snrScaled);

  // Antenna is the high bit in the RSSI_1 value
  // RSSI received is signed, inverted polarity (positive value = -dBm)
  // OpenTX's value is signed and will display +dBm and -dBm properly
  linkStats.uplink_RSSI_1 = -(ls->uplink_RSSI_1);
  linkStats.uplink_RSSI_2 = -(ls->uplink_RSSI_2);
  linkStats.uplink_Link_quality = ls->lq;
#if defined(DEBUG_FREQ_CORRECTION)
  // Don't descale the FreqCorrection value being send in SNR
  linkStats.uplink_SNR = snrScaled;
#else
  linkStats.uplink_SNR = SNR_DESCALE(snrScaled);
#endif
  linkStats.active_antenna = ls->antenna;
  connectionHasModelMatch = ls->modelMatch;
  // -- downlink_SNR / downlink_RSSI is updated for any packet received, not just Linkstats
  // -- uplink_TX_Power is updated when sending to the handset, so it updates when missing telemetry
  // -- rf_mode is updated when we change rates
  // -- downlink_Link_quality is updated before the LQ period is incremented

  // The Rx only has a single radio.  Force the Tx out of Gemini mode.
#if defined(MLINK)
  if (OtaIsMlink)
    MlinkMrSetPeerDual(ls->trueDiversityAvailable); // MLINK: effective mode Off, the user's setting stays
  else
#endif
  if (inGeminiMode() && !ls->trueDiversityAvailable)
  {
      config.SetAntennaMode(TX_RADIO_MODE_SWITCH);
  }
}

/***
 * @brief Receive downlink data from payload buffers in OTA_Packet_s structures and merge Gemini payload buffers
 * @param pi1 packageIndex from Radio.RXdataBuffer
 * @param pi2 packageIndex from Radio.RXdataBufferSecond (not used if not Gemini)
 * @param data1 pointer to payload from Radio.RXdataBuffer
 * @param data2 pointer to payload from Radio.RXdataBufferSecond (not used if not Gemini)
 * @param dataLen sizeof payload data in both data1 and data2
 * @param stubbornAck StubbornSender ack bit from either buffer (should be same)
 */
void ICACHE_RAM_ATTR ProcessOtaDataDl(uint8_t pi1, uint8_t pi2, uint8_t *data1, uint8_t *data2, size_t dataLen, bool stubbornAck)
{
  static uint8_t packageIndexRadio1 = 0xFF;
  static uint8_t packageIndexRadio2 = 0xFF;
  constexpr size_t geminiSpanBufferSize = 2 * ELRS8_DATA_DL_BYTES_PER_CALL; // 2 * whatever the largest payload will be
  static uint8_t geminiSpanBuffer[geminiSpanBufferSize] = {0};

  // Gemini downlink data transfer uses both radios to double to downlink data instead of being redundant copies
  // Build the "span" buffer from the two downlink packet buffers as the two halves come in
  if (inGeminiMode())
  {
      if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1)
      {
          packageIndexRadio1 = pi1;
          memcpy(geminiSpanBuffer, data1, dataLen);
      }
      else
      {
          packageIndexRadio2 = pi1;
          memcpy(&geminiSpanBuffer[dataLen], data1, dataLen);
      }

      if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1 && Radio.hasSecondRadioGotData)
      {
          packageIndexRadio2 = pi2;
          memcpy(&geminiSpanBuffer[dataLen], data2, dataLen);
      }
      else if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_2 && Radio.hasSecondRadioGotData)
      {
          packageIndexRadio1 = pi2;
          memcpy(geminiSpanBuffer, data2, dataLen);
      }

      if (packageIndexRadio1 == packageIndexRadio2 && packageIndexRadio1 != 0xFF)
      {
          DataUlSender.ConfirmCurrentPayload(stubbornAck);
          DataDlReceiver.ReceiveData(packageIndexRadio1, geminiSpanBuffer, 2 * dataLen);
          packageIndexRadio1 = 0xFF;
          packageIndexRadio2 = 0xFF;
      }
  }
  else
  {
      DataUlSender.ConfirmCurrentPayload(stubbornAck);
      DataDlReceiver.ReceiveData(pi1, data1, dataLen);
  }
}

#if defined(BENCH_STATS)
static volatile uint32_t benchDlIrq, benchDlCrc, benchDlBadLen, benchDlNot13, benchUlStartUs, benchDlN[2], benchDlSum[2], benchDlMin[2] = {~0u, ~0u}, benchDlMax[2];
#endif
static bool ICACHE_RAM_ATTR ProcessDownlinkPacket(SX12xxDriverCommon::rx_status const status)
{
#if defined(BENCH_STATS)
  benchDlIrq++;
#endif
  if (status != SX12xxDriverCommon::SX12XX_RX_OK)
  {
    DBGLN("TLM HW CRC error");
    return false;
  }

  OTA_Packet_s * const otaPktPtr = (OTA_Packet_s * const)Radio.RXdataBuffer;
  OTA_Packet_s * const otaPktPtrSecond = (OTA_Packet_s * const)Radio.RXdataBufferSecond;

#if defined(MLINK)
  if (OtaIsMlink)
  {
    uint8_t * const pkt = Radio.RXdataBuffer;
    const uint8_t len = Radio.RXdataLength;
    if (len < 11 || len == OTA8_PACKET_SIZE || !MlinkCrcOk(pkt, len))
    {
#if defined(BENCH_STATS)
      if (len == OTA8_PACKET_SIZE) benchDlBadLen++; else benchDlCrc++;
#endif
      return false;
    }
    if (MlinkInjectLoss())
      return false; // bench loss injection: this downlink "was lost"
    LastTLMpacketRecv_Ms = millis();
    LqTQly.add();
    // marks which radio(s) got this packet: without it GetLastPacketStats() reads no radio and RSSI stays 0
    // (which also blinded the auto-rate policy: a faster rate never looked viable)
    Radio.CheckForSecondPacket();
    // hardware CRC is off: a second radio's packet only counts (RSSI 2, strongest radio) if our CRC passes
    if (Radio.hasSecondRadioGotData && (Radio.RXdataLengthSecond < 11 || !MlinkCrcOk(Radio.RXdataBufferSecond, Radio.RXdataLengthSecond)))
      Radio.hasSecondRadioGotData = false;
    Radio.GetLastPacketStats();
    linkStats.downlink_SNR = SNR_DESCALE(Radio.LastPacketSNRRaw);
    linkStats.downlink_RSSI_1 = Radio.LastPacketRSSI;
    linkStats.downlink_RSSI_2 = Radio.LastPacketRSSI2;
    LinkStatsFromOta((OTA_LinkStats_s *)(pkt + 1));
#if defined(BENCH_STATS)
    mlinkBenchApplyPath(((OTA_LinkStats_s *)(pkt + 1))->SNR);
#endif
    {
      const int8_t r1 = (int8_t)linkStats.downlink_RSSI_1, r2 = (int8_t)linkStats.downlink_RSSI_2;
      const int8_t bestDn = !r1 ? r2 : !r2 ? r1 : (r1 > r2 ? r1 : r2);
      if (bestDn)
        mlinkDnRssiQ = mlinkDnRssiQ ? (int16_t)(mlinkDnRssiQ - (mlinkDnRssiQ >> 2) + bestDn) : (int16_t)(bestDn << 2);
    }
    mlinkSlotsGot |= (pkt[0] & 0x10) ? 2 : 1;
    // after a SYNC frame the RX's "got your last" bit says nothing about our MLINK uplinks (the RX does not feed a
    // SYNC to the endpoint): keep that downlink out of the auto-rate ack counts, like the per-packet CR feedback
    const bool afterSync = MlinkLastUplinkNotMlink();
    MlinkOnPacket(pkt, len);
    if (!(pkt[0] & 0x10) && !afterSync)
    {
      mlinkDlA++;
      if (mlinkEp && mlinkEp->peerGotLast)
        mlinkAckGot++;
    }
#if defined(BENCH_STATS)
    {
      const int got = mlinkEp && mlinkEp->peerGotLast ? 0 : 1; // 1 = the RX missed our uplink
      const uint32_t dt = micros() - benchUlStartUs;
      benchDlN[got]++; benchDlSum[got] += dt;
      if (dt < benchDlMin[got]) benchDlMin[got] = dt;
      if (dt > benchDlMax[got]) benchDlMax[got] = dt;
    }
#endif
    return true;
  }
#endif

  if (!OtaValidatePacketCrc(otaPktPtr))
  {
    DBGLN("TLM crc error");
    return false;
  }

  LastTLMpacketRecv_Ms = millis();
  LqTQly.add();

  Radio.CheckForSecondPacket();
  if (Radio.hasSecondRadioGotData)
  {
    if (!OtaValidatePacketCrc(otaPktPtrSecond))
    {
      Radio.hasSecondRadioGotData = false;
    }
  }

  Radio.GetLastPacketStats();
  linkStats.downlink_SNR = SNR_DESCALE(Radio.LastPacketSNRRaw);
  linkStats.downlink_RSSI_1 = Radio.LastPacketRSSI;
  linkStats.downlink_RSSI_2 = Radio.LastPacketRSSI2;

  // Full res mode
  if (OtaIsFullRes)
  {
    OTA_Packet8_s * const ota8 = (OTA_Packet8_s * const)otaPktPtr;
    OTA_Packet8_s * const ota8Second = (OTA_Packet8_s * const)otaPktPtrSecond;

    switch (otaPktPtr->std.type)
    {
      case PACKET_TYPE_LINKSTATS:
        LinkStatsFromOta(&ota8->data_dl.ul_link_stats.stats);

        ProcessOtaDataDl(
          ota8->data_dl.packageIndex, ota8Second->data_dl.packageIndex,
          ota8->data_dl.ul_link_stats.payload,
          ota8Second->data_dl.ul_link_stats.payload,
          sizeof(ota8->data_dl.ul_link_stats.payload),
          ota8->data_dl.stubbornAck
        );
        break;

      case PACKET_TYPE_DATA:
        if (firmwareOptions.is_airport)
        {
          OtaUnpackAirportData(otaPktPtr, &apOutputBuffer);
        }
        else
        {
          ProcessOtaDataDl(
            ota8->data_dl.packageIndex, ota8Second->data_dl.packageIndex,
            ota8->data_dl.payload,
            ota8Second->data_dl.payload,
            sizeof(ota8->data_dl.payload),
            ota8->data_dl.stubbornAck
          );
        }
        break;
    }
  }
  // Std res mode
  else
  {
    switch (otaPktPtr->std.type)
    {
      case PACKET_TYPE_LINKSTATS:
        LinkStatsFromOta(&otaPktPtr->std.data_dl.ul_link_stats.stats);

        ProcessOtaDataDl(
          otaPktPtr->std.data_dl.packageIndex, otaPktPtrSecond->std.data_dl.packageIndex,
          otaPktPtr->std.data_dl.ul_link_stats.payload,
          otaPktPtrSecond->std.data_dl.ul_link_stats.payload,
          sizeof(otaPktPtr->std.data_dl.ul_link_stats.payload),
          otaPktPtr->std.data_dl.stubbornAck
        );
        break;

      case PACKET_TYPE_DATA:
        if (firmwareOptions.is_airport)
        {
          OtaUnpackAirportData(otaPktPtr, &apOutputBuffer);
        }
        else
        {
          ProcessOtaDataDl(
            otaPktPtr->std.data_dl.packageIndex, otaPktPtrSecond->std.data_dl.packageIndex,
            otaPktPtr->std.data_dl.payload,
            otaPktPtrSecond->std.data_dl.payload,
            sizeof(otaPktPtr->std.data_dl.payload),
            otaPktPtr->std.data_dl.stubbornAck
          );
        }
        break;
    }
  }

  return true;
}

expresslrs_tlm_ratio_e ICACHE_RAM_ATTR UpdateTlmRatioEffective()
{
  expresslrs_tlm_ratio_e ratioConfigured = (expresslrs_tlm_ratio_e)config.GetTlm();
  // default is suggested rate for TLM_RATIO_STD/TLM_RATIO_DISARMED
  expresslrs_tlm_ratio_e retVal = ExpressLRS_currAirRate_Modparams->TLMinterval;
  bool updateTelemDenom = true;

  // TLM ratio is boosted until there is one complete sync cycle with no BoostRequest
  if (syncTelemBoostState == stbBoosting)
  {
    syncTelemBoostState = stbIdle;
  }

  if (syncTelemBoostState == stbRequested)
  {
    syncTelemBoostState = stbBoosting;
    retVal = TLM_RATIO_1_2;
  }
  // If Armed, telemetry is disabled, otherwise use STD
  else if (ratioConfigured == TLM_RATIO_DISARMED)
  {
    if (isArmed)
    {
      retVal = TLM_RATIO_NO_TLM;
      // Avoid updating ExpressLRS_currTlmDenom until connectionState == disconnected
      if (connectionState == connected)
        updateTelemDenom = false;
    }
  }
  else if (ratioConfigured != TLM_RATIO_STD)
  {
    retVal = ratioConfigured;
  }

  if (updateTelemDenom)
  {
    uint8_t newTlmDenom = TLMratioEnumToValue(retVal);
    // Delay going into disconnected state when the TLM ratio increases
    if (connectionState == connected && ExpressLRS_currTlmDenom > newTlmDenom)
      LastTLMpacketRecv_Ms = SyncPacketLastSent;
    ExpressLRS_currTlmDenom = newTlmDenom;
  }

  return retVal;
}

uint8_t ICACHE_RAM_ATTR txConfiguredRate();

void ICACHE_RAM_ATTR GenerateSyncPacketData(OTA_Sync_s * const syncPtr)
{
  const uint8_t SwitchEncMode = config.GetSwitchMode();
  uint8_t Index = (syncSpamCounter) ? txConfiguredRate() : ExpressLRS_currAirRate_Modparams->index;
#if defined(MLINK)
  // MLINK has no user-chosen rate: a SYNC always names the rung on the air, or the RX drops its lock to follow it
  if (OtaIsMlink)
    Index = ExpressLRS_currAirRate_Modparams->index;
#endif

  if (syncSpamCounter)
    --syncSpamCounter;

  if (syncSpamCounterAfterRateChange && Index == ExpressLRS_currAirRate_Modparams->index)
  {
    --syncSpamCounterAfterRateChange;
    if (connectionState == connected) // We are connected again after a rate change.  No need to keep spaming sync.
      syncSpamCounterAfterRateChange = 0;
  }

  SyncPacketLastSent = millis();

  expresslrs_tlm_ratio_e newTlmRatio = UpdateTlmRatioEffective();

  syncPtr->fhssIndex = FHSSgetCurrIndex();
  syncPtr->nonce = OtaNonce;
  syncPtr->rfRateEnum = get_elrs_airRateConfig(Index)->enum_rate;
  syncPtr->switchEncMode = SwitchEncMode;
  syncPtr->newTlmRatio = newTlmRatio - TLM_RATIO_NO_TLM;
  syncPtr->geminiMode = inGeminiMode();
  syncPtr->otaProtocol = config.GetLinkMode();
  syncPtr->UID4 = UID[4];
  syncPtr->UID5 = UID[5];

  // For model match, the last byte of the binding ID is XORed with the inverse of the modelId
  if (!InBindingMode && config.GetModelMatch())
  {
    syncPtr->UID5 ^= (~crsfTransmitter.modelId) & MODELMATCH_MASK;
  }
}

// The rate to run from the config. MAVLink link mode is MLINK: it starts on the rendezvous rung and auto-rate is
// the only thing that moves it. The stored rate belongs to Normal mode and is kept for when the user goes back
// (an MLINK rung stored by an older build falls back to 250 Hz).
uint8_t ICACHE_RAM_ATTR txConfiguredRate()
{
#if defined(MLINK)
  if (config.GetLinkMode() == TX_MAVLINK_MODE && mlinkRendezvousRate() != 0xFF)
    return mlinkRendezvousRate();
  if (isMlinkRate(config.GetRate()))
    return enumRatetoIndexSafe(RATE_LORA_2G4_250HZ);
#endif
  return config.GetRate();
}

uint8_t adjustPacketRateForBaud(const uint8_t rateIndex)
{
  return get_elrs_HandsetRate_max(rateIndex, handset->getMinPacketInterval());
}

uint8_t adjustSwitchModeForAirRate(OtaSwitchMode_e eSwitchMode, uint8_t packetSize)
{
    // Only the fullres modes have 3 switch modes, so reset the switch mode if outside the
    // range for 4ch mode
    if (packetSize == OTA4_PACKET_SIZE && eSwitchMode > smHybridOr16ch)
        return smWideOr8ch;
    return eSwitchMode;
}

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
#ifndef MLINK_AR_DOWN_DB
#define MLINK_AR_DOWN_DB 0   // step to a more robust rate below this RSSI margin over the current rate's sensitivity
#endif
#ifndef MLINK_AR_UP_DB
#define MLINK_AR_UP_DB 4     // step to a faster rate when it would still have this much margin
#endif
#ifndef MLINK_AR_LQ_DOWN
#define MLINK_AR_LQ_DOWN 50
#endif
#ifndef MLINK_AR_LQ_UP
#define MLINK_AR_LQ_UP 70    // a faster rate is only tried from a link that is mostly getting through
#endif
#ifndef MLINK_AR_ANNOUNCE
#define MLINK_AR_ANNOUNCE 5  // fewest frames a switch is announced for (in every uplink) before it takes effect
#endif
// The announcement is sized so the RX misses every copy with odds below MLINK_AR_MISS_PPM (losses taken as
// independent: (1 - LQ)^frames), and spans at least MLINK_AR_ANNOUNCE_MIN_MS so one fade at M20 (100 ms = 5 frames)
// can't eat all of it. Capped at MLINK_AR_ANNOUNCE_MAX_MS: a step down that waits longer than that is worse than the
// odds it buys. A missed switch costs the grace period plus a rendezvous (~8-10 s).
#ifndef MLINK_AR_MISS_PPM
#define MLINK_AR_MISS_PPM 100 // 1e-4
#endif
#ifndef MLINK_AR_ANNOUNCE_MIN_MS
#define MLINK_AR_ANNOUNCE_MIN_MS 300
#endif
#ifndef MLINK_AR_ANNOUNCE_MAX_MS
#define MLINK_AR_ANNOUNCE_MAX_MS 2000
#endif
#ifndef MLINK_AR_HOLD_MS
#define MLINK_AR_HOLD_MS 1000
#endif
#ifndef MLINK_AR_EARLY_MIN
#define MLINK_AR_EARLY_MIN 20 // early phase: frames of evidence (since connecting or the last switch) before a verdict
#endif
#ifndef MLINK_AR_EARLY_MIN_SLOW
#define MLINK_AR_EARLY_MIN_SLOW 8 // ...or this many over at least 1 s (slow rungs)
#endif
#ifndef MLINK_AR_EARLY_LQ
#define MLINK_AR_EARLY_LQ 90  // early phase: delivered share (both ways) needed to jump up
#endif
#ifndef MLINK_GRACE_MS
#define MLINK_GRACE_MS 4000   // after the last downlink, stay on the rung this long (fades, shadowed turns), then meet
#endif
#ifndef MLINK_RDV_REARM_MS
#define MLINK_RDV_REARM_MS 6000 // waiting at the rendezvous: go back to the sync channel this often
#endif
// MLINK link adaptation (TX, loop context): RSSI margin = min(up, down RSSI) - rate sensitivity. RSSI does not depend
// on the rate, so it also predicts the margin a faster rate would have (SNR would not: it scales with bandwidth).
static int16_t mlinkPinnedRate = -1;
// frames to announce a switch for at the current rung, given the LQ the RX is getting our uplinks at
static uint8_t mlinkAnnounceFrames(uint8_t lq)
{
  const uint32_t frameUs = std::max<uint32_t>(MlinkFrameUs(), 1000);
  const uint32_t minK = std::max<uint32_t>(MLINK_AR_ANNOUNCE, (MLINK_AR_ANNOUNCE_MIN_MS * 1000U + frameUs - 1) / frameUs);
  // the switch frame is named by nonce & 0xFF: stay well inside half the nonce space
  const uint32_t maxK = std::min<uint32_t>(100, std::max<uint32_t>(minK, MLINK_AR_ANNOUNCE_MAX_MS * 1000U / frameUs));
  uint32_t k = minK;
  if (lq < 100)
  {
    // smallest k with (1 - lq)^k < MLINK_AR_MISS_PPM / 1e6; lq 0 means no evidence it gets through at all
    const float miss = (100 - lq) / 100.0f;
    const float want = logf(MLINK_AR_MISS_PPM / 1e6f) / logf(miss);
    k = (lq == 0) ? maxK : std::max<uint32_t>(k, (uint32_t)ceilf(want));
  }
  return (uint8_t)std::min(k, maxK);
}
#if defined(BENCH_STATS)
static volatile int16_t benchArRssi, benchArMargin, benchArUpMargin;
static volatile uint8_t benchArGood, benchArBad, benchArLq, benchArAnn;
#endif
// Dynamic power and auto-rate both run on the TX and must not fight. The order is:
//  - weakening: power goes up to the configured limit before the rate steps down,
//  - strengthening: the rate steps up before power comes down.
// Auto-rate judges faster rungs at full power too, raises power when that is what a climb needs, and holds dynamic
// power's decreases while a faster rung is reachable (or a switch is pending, or a power raise is being judged).
#ifndef MLINK_AR_PWR_SETTLE_MS
#define MLINK_AR_PWR_SETTLE_MS 400 // after raising power, wait this long (and >= 3 frames) before judging the margin
#endif
#ifndef MLINK_AR_PWR_UP_EXTRA_DB
#define MLINK_AR_PWR_UP_EXTRA_DB 2 // raising power for a climb needs this much more margin than the climb itself
#endif
#ifndef MLINK_AR_PWR_TRY_MS
#define MLINK_AR_PWR_TRY_MS 5000   // a raise for a faster rung that hasn't produced the climb by now failed...
#endif
#ifndef MLINK_AR_PWR_BACKOFF_MS
#define MLINK_AR_PWR_BACKOFF_MS 10000 // ...and blocks the next such raise this long, doubling up to 8x
#endif
static bool mlinkPwrWantUp = false;      // a faster rung is reachable at full power
static uint32_t mlinkPwrRaisedMs = 0;    // when auto-rate last raised power (0 = not judging a raise)
static uint32_t mlinkPwrTryMs = 0;       // a raise for a faster rung is under way since (0 = none)
static uint8_t mlinkPwrTryPos = 0;       // ...for this position in the fast -> robust order
static uint32_t mlinkPwrBackoffUntil = 0, mlinkPwrBackoffMs = MLINK_AR_PWR_BACKOFF_MS;
#ifndef MLINK_AR_PWR_FLOOR_DB
#define MLINK_AR_PWR_FLOOR_DB 3 // dynamic power may not take a step that leaves the uplink margin under DOWN_DB + this
#endif
static int16_t mlinkUpMargin = 127; // uplink RSSI over the current rung's sensitivity (TX power only moves the uplink)
#if defined(BENCH_STATS)
static volatile int16_t benchArFull;
#endif
static uint8_t mlinkPwrDbm(uint8_t level)
{
  static const uint8_t dbm[PWR_COUNT] = {10, 14, 17, 20, 24, 27, 30, 33};
  return dbm[level < PWR_COUNT ? level : PWR_COUNT - 1];
}
// dB of TX power dynamic power may still add (0 when dynamic power is off: the TX already runs the set power)
static int mlinkPwrHeadroomDb()
{
#if defined(MLINK_BENCH_NO_PWR_ORDER)
  return 0; // bench A/B: the two loops run independently, as before
#endif
  if (!config.GetDynamicPower())
    return 0;
  // the configured power can sit above what this hardware may run (setPower clamps it): that is no headroom, or
  // every weak spell asks for a raise that changes nothing and auto-rate never steps down
  const uint8_t cfg = std::min<uint8_t>(config.GetPower(), POWERMGNT::getMaxPower()), cur = POWERMGNT::currPower();
  return cfg > cur ? mlinkPwrDbm(cfg) - mlinkPwrDbm(cur) : 0;
}
static uint32_t mlinkPwrSettleMs()
{
  return std::max<uint32_t>(MLINK_AR_PWR_SETTLE_MS, 3 * MlinkFrameUs() / 1000);
}
// dynamic power asks before each decrease (except the overload one)
bool MlinkDynPowerHoldDown()
{
#if defined(MLINK_BENCH_NO_PWR_ORDER)
  return false;
#endif
  if (!OtaIsMlink || connectionState != connected)
    return false;
  if (mlinkPwrWantUp || MlinkPendingSwitch() >= 0 || (mlinkPwrRaisedMs && millis() - mlinkPwrRaisedMs < 2 * mlinkPwrSettleMs()))
    return true;
  // the floor: trimming to the edge of the step-down line made a sawtooth on the fastest rung (trim, dip below 0,
  // auto-rate back to full power, trim again, every 3-5 s on the bench)
  const uint8_t cur = POWERMGNT::currPower();
  const int stepDb = cur > 0 ? mlinkPwrDbm(cur) - mlinkPwrDbm(cur - 1) : 0;
  return mlinkUpMargin - stepDb < MLINK_AR_DOWN_DB + MLINK_AR_PWR_FLOOR_DB;
}

static void mlinkAutoRate(uint32_t now)
{
  static uint32_t lastEval = 0, holdUntil = 0;
  static uint8_t badCnt = 0, goodCnt = 0;
  static int16_t &pinned = mlinkPinnedRate; // a rate pinned from the GCS side (bench / user), -1 = automatic
#if defined(BENCH_STATS)
  benchTxDbm = (int8_t)mlinkPwrDbm(POWERMGNT::currPower()); // for the ISR's modeled uplink
  if (mlinkEp && mlinkEp->localPathCmd >= 0)
  {
    benchPathDb = mlinkEp->localPathCmd;
    benchDnOffDb = mlinkEp->localDnOffCmd;
    mlinkEp->localPathCmd = -1;
    if (mlinkEp->localDynCmd >= 0)
      config.SetDynamicPower(mlinkEp->localDynCmd != 0);
    if (mlinkEp->localPwrCmd >= 0)
    {
      config.SetPower((PowerLevels_e)mlinkEp->localPwrCmd);
      POWERMGNT::setPower((PowerLevels_e)mlinkEp->localPwrCmd);
    }
    DBGLN("bench path loss %d dB, dynpower %d, power %u", benchPathDb, config.GetDynamicPower(), config.GetPower());
  }
#endif
  const int16_t cmd = MlinkTakeLocalRateCmd();
  if (cmd >= -1 && (cmd == -1 || isMlinkRate((uint8_t)cmd)))
    pinned = cmd;
  static uint32_t connectedSince = 0;
  if (connectionState != connected)
  {
    connectedSince = 0;
    mlinkDnRssiQ = 0;
    MlinkResetPeerCaps();
    // a switch announced into a link that then dropped never happened: the RX meets us on the rendezvous rung
    if (MlinkPendingSwitch() >= 0)
      MlinkCancelSwitch();
  }
  else if (!connectedSince)
    connectedSince = now;
  if (!OtaIsMlink || connectionState != connected || MlinkPendingSwitch() >= 0 || now - lastEval < 100)
    return;
  if (pinned >= 0)
  {
    lastEval = now;
    if (ExpressLRS_currAirRate_Modparams->index != pinned &&
        (get_elrs_airRateConfig((uint8_t)pinned)->enum_rate != RATE_MLINK_2G4_M12 || MlinkPeerSupports1625()))
    {
      const uint8_t annFrames = mlinkAnnounceFrames(linkStats.uplink_Link_quality);
      if (MlinkTxScheduleSwitch((uint8_t)pinned, OtaNonce, annFrames))
      {
#if defined(BENCH_STATS)
        benchArAnn = annFrames;
#endif
      }
    }
    return;
  }
  lastEval = now;
  // the MLINK rates ordered fast (least sensitive) -> robust
  uint8_t order[RATE_MAX], n = 0;
  for (uint8_t i = 0; i < RATE_MAX; i++)
    if (isMlinkRate(i) && (get_elrs_airRateConfig(i)->enum_rate != RATE_MLINK_2G4_M12 || MlinkPeerSupports1625()))
    {
      uint8_t j = n++;
      while (j > 0 && get_elrs_RFperfParams(order[j - 1])->RXsensitivity < get_elrs_RFperfParams(i)->RXsensitivity)
      {
        order[j] = order[j - 1];
        j--;
      }
      order[j] = i;
    }
  int pos = -1;
  for (uint8_t k = 0; k < n; k++)
    if (order[k] == ExpressLRS_currAirRate_Modparams->index)
      pos = k;
  if (pos < 0)
    return;
  // best antenna; 0 = no reading (a single-radio side leaves RSSI_2 at 0, which a plain max would pick over -40)
  const auto best = [](uint8_t r1, uint8_t r2) -> int8_t {
    const int8_t a = (int8_t)r1, b = (int8_t)r2;
    return !a ? b : !b ? a : std::max(a, b);
  };
  const int16_t dnQ = mlinkDnRssiQ;
  const int8_t dn = dnQ ? (int8_t)((dnQ + 2) >> 2) : best(linkStats.downlink_RSSI_1, linkStats.downlink_RSSI_2);
  const int8_t up = best(linkStats.uplink_RSSI_1, linkStats.uplink_RSSI_2);
  const int rssi = std::min<int>(dn ? dn : -127, up ? up : -127);
  uint8_t lq = std::min(linkStats.downlink_Link_quality, linkStats.uplink_Link_quality);
  const int margin = rssi - get_elrs_RFperfParams(order[pos])->RXsensitivity;
  mlinkUpMargin = up ? up - get_elrs_RFperfParams(order[pos])->RXsensitivity : 127;
  // Early phase: both LQ windows (ours and the RX's) count up from 0 over 100 frames after a (re)connect, and they
  // span rate switches. Until 100 frames have passed since connecting, judge on what happened since the connect or
  // the last rate change instead: share of frames whose downlink arrived, times share of those whose RX got our
  // uplink. No verdict before MLINK_AR_EARLY_MIN frames of evidence.
  static uint32_t connFrames = 0, baseConn = 0, baseFrames = 0, baseDl = 0, baseAck = 0, baseMs = 0;
  static uint8_t baseRate = 0xFF;
  if (baseConn != connectedSince)
  {
    baseConn = connectedSince;
    connFrames = mlinkFrames;
    baseRate = 0xFF;
  }
  if (baseRate != ExpressLRS_currAirRate_Modparams->index)
  {
    baseRate = ExpressLRS_currAirRate_Modparams->index;
    baseFrames = mlinkFrames; baseDl = mlinkDlA; baseAck = mlinkAckGot; baseMs = now;
  }
  const bool early = mlinkFrames - connFrames < 100;
  if (early)
  {
    const uint32_t f = mlinkFrames - baseFrames, d = mlinkDlA - baseDl, a = mlinkAckGot - baseAck;
    // enough evidence: MLINK_AR_EARLY_MIN frames, or on a slow rung MLINK_AR_EARLY_MIN_SLOW frames over at least a
    // second (20 frames are 3 s at M150; a wrong jump costs one quick step back down)
    const bool enough = f >= MLINK_AR_EARLY_MIN || (f >= MLINK_AR_EARLY_MIN_SLOW && now - baseMs >= 1000);
    if (!enough || d == 0)
    {
      if (enough)
        lq = 0; // frames went out and nothing came back
      else
        return;
    }
    else
      lq = (uint8_t)std::min<uint32_t>(100, (d * 100 / f) * a / d);
  }
  // fastest rung (lowest order position) that keeps the up-switch margin: RSSI does not depend on the rate
  int fastest = -1;
  for (int k = 0; k < pos; k++)
    if (rssi - get_elrs_RFperfParams(order[k])->RXsensitivity >= MLINK_AR_UP_DB)
    {
      fastest = k;
      break;
    }
  // the same at full power: only the uplink gains (the downlink is the RX's power, which we don't set)
  const int headDb = mlinkPwrHeadroomDb();
  const int rssiFull = std::min<int>((up ? up : -127) + headDb, dn ? dn : -127);
  // full power has to clear the climb margin by MLINK_AR_PWR_UP_EXTRA_DB: right at the edge, RSSI noise made it raise
  // power, miss the climb, let power fall back and raise again every 1-3 s
  int fastestFull = -1;
  for (int k = 0; k < pos; k++)
    if (rssiFull - get_elrs_RFperfParams(order[k])->RXsensitivity >= MLINK_AR_UP_DB + MLINK_AR_PWR_UP_EXTRA_DB)
    {
      fastestFull = k;
      break;
    }
#if defined(BENCH_STATS)
  benchArFull = rssiFull;
#endif
  // a raise for a faster rung either produces the climb within MLINK_AR_PWR_TRY_MS or backs off (doubling)
  if (mlinkPwrTryMs)
  {
    if (pos <= mlinkPwrTryPos)
    {
      mlinkPwrTryMs = 0;
      mlinkPwrBackoffMs = MLINK_AR_PWR_BACKOFF_MS;
    }
    else if (now - mlinkPwrTryMs > MLINK_AR_PWR_TRY_MS)
    {
      mlinkPwrTryMs = 0;
      mlinkPwrBackoffUntil = now + mlinkPwrBackoffMs;
      mlinkPwrBackoffMs = std::min<uint32_t>(2 * mlinkPwrBackoffMs, 8 * MLINK_AR_PWR_BACKOFF_MS);
    }
  }
  const bool backoff = (int32_t)(mlinkPwrBackoffUntil - now) > 0;
  mlinkPwrWantUp = fastestFull >= 0 && !backoff;
  const bool judgingRaise = mlinkPwrRaisedMs && now - mlinkPwrRaisedMs < mlinkPwrSettleMs();
  if (!judgingRaise)
    mlinkPwrRaisedMs = 0;
  // strengthening: a faster rung needs more power than we run now, so add it before anything else
  if (headDb > 0 && mlinkPwrWantUp && (fastest < 0 || fastestFull < fastest) && !judgingRaise && !mlinkPwrTryMs)
  {
    POWERMGNT::setPower((PowerLevels_e)config.GetPower());
    mlinkPwrRaisedMs = now ? now : 1;
    mlinkPwrTryMs = now ? now : 1;
    mlinkPwrTryPos = (uint8_t)fastestFull;
    DBGLN("mlink power up for a faster rung (rssi %d, %d at full)", rssi, rssiFull);
    return;
  }
  if (judgingRaise)
    return; // the new power isn't in the link stats yet
  int target = -1;
#if defined(BENCH_STATS)
  benchArRssi = rssi; benchArMargin = margin; benchArLq = lq;
  benchArUpMargin = pos > 0 ? rssi - get_elrs_RFperfParams(order[pos - 1])->RXsensitivity : -999;
#endif
  static uint32_t lastDlSeen = 0, lastFrSeen = 0;
  const uint32_t curDl = LastTLMpacketRecv_Ms, curFr = mlinkFrames;
  const bool newDl = curDl != lastDlSeen;
  const bool newFr = curFr != lastFrSeen;
  if (newDl) lastDlSeen = curDl;
  if (newFr) lastFrSeen = curFr;
  if ((lq < MLINK_AR_LQ_DOWN || margin < MLINK_AR_DOWN_DB) && pos + 1 < n)
  {
    goodCnt = 0;
    // weakening with power to spare: go to full power first, and only step down if that doesn't fix it. Only when
    // power can help: the uplink is the short side (a downlink-limited margin doesn't move with our power), or LQ is
    // what's failing (more power buys SNR against interference too).
    if (headDb > 0 && (rssiFull > rssi || lq < MLINK_AR_LQ_DOWN))
    {
      POWERMGNT::setPower((PowerLevels_e)config.GetPower());
      mlinkPwrRaisedMs = now ? now : 1;
      badCnt = 0;
      DBGLN("mlink power up before stepping down (rssi %d lq %u)", rssi, lq);
    }
    else if ((lq < MLINK_AR_LQ_DOWN ? newFr : newDl) && ++badCnt >= 3)
      target = order[pos + 1];
  }
  else
  {
    badCnt = 0;
    if (fastest >= 0 && (int32_t)(now - holdUntil) >= 0 && lq >= (early ? MLINK_AR_EARLY_LQ : MLINK_AR_LQ_UP))
    {
      // early: the since-connect evidence already covers MLINK_AR_EARLY_MIN frames, go now
      if (early || (newDl && ++goodCnt >= 20))
        target = order[fastest];
    }
    else
      goodCnt = 0;
  }
#if defined(BENCH_STATS)
  benchArGood = goodCnt; benchArBad = badCnt;
#endif
  // the RX has to hear the announcement: size it on the worse of our LQ estimate and the RX's uplink LQ
  const uint8_t annFrames = mlinkAnnounceFrames(early ? lq : std::min(lq, linkStats.uplink_Link_quality));
  if (target >= 0 && MlinkTxScheduleSwitch((uint8_t)target, OtaNonce, annFrames))
  {
    holdUntil = now + MLINK_AR_HOLD_MS;
    badCnt = goodCnt = 0;
#if defined(BENCH_STATS)
    benchArAnn = annFrames;
#endif
    DBGLN("mlink rate %u -> %u (rssi %d lq %u ann %u)", ExpressLRS_currAirRate_Modparams->index, target, rssi, lq, annFrames);
  }
}
#endif

void SetRFLinkRate(uint8_t index) // Set speed of RF link
{
  expresslrs_mod_settings_s *const ModParams = get_elrs_airRateConfig(index);
  expresslrs_rf_pref_params_s *const RFperf = get_elrs_RFperfParams(index);
  // Binding always uses invertIQ
  bool invertIQ = InBindingMode || (UID[5] & 0x01);
  OtaSwitchMode_e newSwitchMode = (OtaSwitchMode_e)config.GetSwitchMode();

  const bool subGHz = RadioBandMod::isB900(ModParams->radio_type);

  if ((ModParams == ExpressLRS_currAirRate_Modparams)
    && (RFperf == ExpressLRS_currAirRate_RFperfParams)
    && (subGHz || invertIQ == Radio.IQinverted)
    && (OtaSwitchModeCurrent == newSwitchMode)
    && (!InBindingMode))  // binding mode must always execute code below to set frequency
    return;

  DBGLN("set rate %u", index);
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
#elif defined(RADIO_LR1121) || defined(RADIO_LR2021)
               , ModParams->radio_type, (uint8_t)UID[5], (uint8_t)UID[4]
#if defined(RADIO_LR2021)
               ,OtaGetUidSeed(), OtaCrcInitializer
#endif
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

  Radio.FuzzySNRThreshold = (RFperf->DynpowerSnrThreshUp == DYNPOWER_SNR_THRESH_NONE) ? 0 : (RFperf->DynpowerSnrThreshUp - RFperf->DynpowerSnrThreshDn);

  if (inGeminiMode() || FHSSuseDualBand)
  {
    Radio.SetFrequencyReg(FHSSgetInitialGeminiFreq(), SX12XX_Radio_2, false);
  }

  // InitialFreq has been set, so lets also reset the FHSS Idx and Nonce.
  FHSSsetCurrIndex(0);
  OtaNonce = 0;

#if defined(MLINK)
    if (isMlinkRate(index))
    {
        MlinkInit(true);
        MlinkMrInit(isDualRadio());
        MlinkMrRequest(txMultiRadioMode());
        mlinkPrepareAll(ModParams);
    }
#endif
  OtaUpdateSerializers(newSwitchMode, ModParams->PayloadLength);
  DataUlSender.setMaxPackageIndex(ELRS_MSP_MAX_PACKAGES);
  DataDlReceiver.setMaxPackageIndex(OtaIsFullRes ? ELRS8_DATA_DL_MAX_PACKAGES : ELRS4_DATA_DL_MAX_PACKAGES);

  ExpressLRS_currAirRate_Modparams = ModParams;
  ExpressLRS_currAirRate_RFperfParams = RFperf;
  linkStats.rf_Mode = ModParams->enum_rate;

  handset->setPacketInterval(interval * ExpressLRS_currAirRate_Modparams->numOfSends);
  setConnectionState(disconnected);
  rfModeLastChangedMS = millis();
}

void ICACHE_RAM_ATTR SendRCdataToRF()
{
  // Do not send a stale channels packet to the RX if one has not been received from the handset
  // *Do* send data if a packet has never been received from handset and the timer is running
  // this is the case when bench testing and TXing without a handset
  bool dontSendChannelData = false;
  uint32_t lastRcData = handset->GetRCdataLastRecv();
  if (lastRcData && (micros() - lastRcData > 1000000))
  {
    // The tx is in Mavlink mode and without a valid crsf or RC input.  Do not send stale or fake zero packet RC!
    // Only send SYNC and DATA packets.
    if (config.GetLinkMode() == TX_MAVLINK_MODE)
    {
      dontSendChannelData = true;
    }
    else
    {
      return;
    }
  }

  busyTransmitting = true;

  uint32_t const now = millis();
  // ESP requires word aligned buffer
  WORD_ALIGNED_ATTR OTA_Packet_s otaPkt = {0};
  static uint8_t syncSlot;
#if defined(MLINK)
  static WORD_ALIGNED_ATTR uint8_t mlinkPkt[RXBuffSize];
  static WORD_ALIGNED_ATTR uint8_t mlinkPktB[RXBuffSize]; // multi-radio speed: packet B (second frequency)
  uint8_t mlinkLen = 0;
  bool mlinkHasB = false;
  // LBT: the radios whose channel is clear, checked before the uplink is built (All without LBT)
  SX12XX_Radio_Number_t mlinkClear = SX12XX_Radio_All;
  [[maybe_unused]] bool mlinkLbtChecked = false;
#endif

  const bool isTlmDisarmed = config.GetTlm() == TLM_RATIO_DISARMED;
  uint32_t SyncInterval = (connectionState == connected && !isTlmDisarmed) ? ExpressLRS_currAirRate_RFperfParams->SyncPktIntervalConnected : ExpressLRS_currAirRate_RFperfParams->SyncPktIntervalDisconnected;
  bool skipSync = InBindingMode ||
    // TLM_RATIO_DISARMED keeps sending sync packets even when armed until the RX stops sending telemetry and the TLM=Off has taken effect
    (isTlmDisarmed && isArmed && (ExpressLRS_currTlmDenom == 1));

  uint8_t NonceFHSSresult = OtaNonce % ExpressLRS_currAirRate_Modparams->FHSShopInterval;

  // Sync spam only happens on slot 1 and 2 and can't be disabled. MLINK hops every frame (FHSShopInterval 1, so the
  // slot is always 0): there every frame is a sync spam slot, or a model match / switch mode change never got its
  // SYNCs out and waited for the regular ones on the sync channel (one pass per FHSS cycle, 12 s at M150).
  const bool syncSpamSlot = NonceFHSSresult == 1 || NonceFHSSresult == 2 || ExpressLRS_currAirRate_Modparams->FHSShopInterval == 1;
#if defined(MLINK)
  // Do not let syncSpamCounter swallow a pending rate-switch 'R' announcement (only 5 frames on M150).
  const bool mlinkAnnPending = OtaIsMlink && MlinkPendingSwitch() >= 0;
#else
  const bool mlinkAnnPending = false;
#endif
  if (!mlinkAnnPending && (syncSpamCounter || (syncSpamCounterAfterRateChange && FHSSonSyncChannel())) && syncSpamSlot)
  {
    otaPkt.std.type = PACKET_TYPE_SYNC;
    GenerateSyncPacketData(OtaIsFullRes ? &otaPkt.full.sync.sync : &otaPkt.std.sync);
    syncSlot = 0; // reset the sync slot in case the new rate (after the syncspam) has a lower FHSShopInterval
  }
  // Regular sync rotates through 4x slots, twice on each slot, and telemetry pushes it to the next slot up
  // But only on the sync FHSS channel and with a timed delay between them
  else if ((!skipSync) && ((syncSlot / 2) <= NonceFHSSresult) && (now - SyncPacketLastSent > SyncInterval) && FHSSonSyncChannel())
  {
    otaPkt.std.type = PACKET_TYPE_SYNC;
    GenerateSyncPacketData(OtaIsFullRes ? &otaPkt.full.sync.sync : &otaPkt.std.sync);
    syncSlot = (syncSlot + 1) % (ExpressLRS_currAirRate_Modparams->FHSShopInterval * 2);
  }
  else
  {
#if defined(MLINK)
    if (OtaIsMlink)
    {
      WORD_ALIGNED_ATTR OTA_Packet_s rc = {0};
      OtaPackChannelData(&rc, ChannelData, false);
      if (dontSendChannelData)
        rc.full.rc.packetType = PACKET_TYPE_DATA; // no fresh RC: the RX must not output channels
      MlinkTxSetQuiet(connectionState != connected);
      if (LbtIsEnabled)
      {
        // before the build: building commits ARQ, stream and grant state for a packet that then has to go out
        mlinkClear = LbtChannelIsClear(isDualRadio() ? SX12XX_Radio_All : SX12XX_Radio_1);
        mlinkLbtChecked = true;
        // speed: A must go on radio 1 (the primary frequency), B alone is no use
        if (isDualRadio() && MlinkMrMode() == MLINK_MR_SPEED && !(mlinkClear & SX12XX_Radio_1))
          mlinkClear = SX12XX_Radio_NONE;
      }
      if (mlinkClear != SX12XX_Radio_NONE)
        mlinkLen = MlinkBuildUplink(mlinkPkt, (uint8_t *)&rc, mlinkClear == SX12XX_Radio_All ? mlinkPktB : nullptr, &mlinkHasB);
    }
    else
#endif
    if (firmwareOptions.is_airport)
    {
      OtaPackAirportData(&otaPkt, &apInputBuffer);
    }
    else if ((NextPacketIsDataUl && DataUlSender.IsActive()) || dontSendChannelData)
    {
      otaPkt.std.type = PACKET_TYPE_DATA;
      if (OtaIsFullRes)
      {
        otaPkt.full.data_ul.packageIndex = DataUlSender.GetCurrentPayload(
          otaPkt.full.data_ul.payload,
          sizeof(otaPkt.full.data_ul.payload));
        if (config.GetLinkMode() == TX_MAVLINK_MODE)
          otaPkt.full.data_ul.stubbornAck = DataDlReceiver.GetCurrentConfirm();
      }
      else
      {
        otaPkt.std.data_ul.packageIndex = DataUlSender.GetCurrentPayload(
          otaPkt.std.data_ul.payload,
          sizeof(otaPkt.std.data_ul.payload));
        if (config.GetLinkMode() == TX_MAVLINK_MODE)
          otaPkt.std.data_ul.stubbornAck = DataDlReceiver.GetCurrentConfirm();
      }

      // send channel data next so the channel messages also get sent during data uplink transmissions
      NextPacketIsDataUl = false;
      // counter can be increased even for normal DataUl messages since it's reset if a real bind message should be sent
      BindingSendCount++;
      // If not in TlmBurst, request a sync packet soon to trigger higher download bandwidth for reply
      if (syncTelemBoostState == stbIdle)
        syncSpamCounter = 1;
      syncTelemBoostState = stbRequested;
    }
    else
    {
      // always enable DataUl after a channel package since the slot is only used if DataUlSender has data to send
      NextPacketIsDataUl = true;

      OtaPackChannelData(&otaPkt, ChannelData, DataDlReceiver.GetCurrentConfirm());
    }
  }

  ///// Next, Calculate the CRC and put it into the buffer /////
  OtaGeneratePacketCrc(&otaPkt);

  SX12XX_Radio_Number_t transmittingRadio = SX12XX_Radio_All;

  if (isDualRadio()
#if defined(MLINK)
      // MLINK repurposes config.GetAntennaMode() for Multi-Radio {Off, Redundancy, Speed}; keep SX12XX_Radio_All
      // so SYNCs go on primary+gemini, LBT ANDs against both radios, and Off keeps diversity TX selection.
      && !OtaIsMlink
#endif
  )
  {
    // Single antenna modes: tx on one antenna, and true diversity rx for tlm reception.
    switch (config.GetAntennaMode())
    {
    case TX_RADIO_MODE_ANT_1:
      transmittingRadio = SX12XX_Radio_1;
      break;
    case TX_RADIO_MODE_ANT_2:
      transmittingRadio = SX12XX_Radio_2;
      break;
    case TX_RADIO_MODE_SWITCH:
      static boolean toggle = false;
      transmittingRadio = (toggle ^= true) ? SX12XX_Radio_1 : SX12XX_Radio_2;
      break;
    default:
      break;
    }
  }

#if defined(Regulatory_Domain_EU_CE_2400)
#if defined(MLINK)
  if (mlinkLbtChecked)
    transmittingRadio = (SX12XX_Radio_Number_t)(transmittingRadio & mlinkClear); // checked before the build
  else
#endif
  transmittingRadio = LbtChannelIsClear(transmittingRadio);   // weed out the radio(s) if channel in use

#if defined(MLINK)
  if (transmittingRadio == SX12XX_Radio_NONE && OtaIsMlink)
  {
    // MLINK: nothing was built. The RX still sends its downlink in its slot (at the gDef grant): listen for it now.
    // A deferred TXdoneCallback after the rate's worst-case ToA (65 ms at M150) would miss it.
    MlinkTxSkipped();
    busyTransmitting = false;
    Radio.RXnb();
    TelemetryRcvPhase = ttrpExpectingTelem;
    return;
  }
#endif
  if (transmittingRadio == SX12XX_Radio_NONE)
  {
    // No packet will be sent due to LBT.
    // Defer TXdoneCallback() to prepare for TLM when the IRQ is normally triggered.
    deferExecutionMicros(ExpressLRS_currAirRate_RFperfParams->TOA, Radio.TXdoneCallback);
  }
  else
#endif
  {
#if defined(MLINK)
    if (mlinkLen)
    {
      if (MlinkInjectLoss())
      {
        // bench loss injection: the uplink "is lost" (the RX still sends its downlink in its slot): just listen
        busyTransmitting = false;
        Radio.RXnb();
        TelemetryRcvPhase = ttrpExpectingTelem;
        return;
      }
#if defined(BENCH_STATS)
      benchTxStartUs = micros();
      benchUlStartUs = benchTxStartUs;
      benchTxLen = mlinkLen;
#endif
      Radio.TxLen = mlinkLen;
      Radio.TxCr = MlinkPktCr();
      mlinkFrames++;
#if defined(MLINK_BENCH_BURST)
#if !defined(MLINK_BENCH_LINKRADIO) || MLINK_BENCH_LINKRADIO == 1
      transmittingRadio = SX12XX_Radio_1; // radio 2 is the co-located burst source
#else
      transmittingRadio = SX12XX_Radio_2; // radio 1 is the co-located burst source
#endif
      MlinkBenchBurstArm(mlinkLen);
      mlinkHasB = false;
#else
      {
        // multi-radio: radio 1 sits on the primary frequency, radio 2 on the second one (see the hop at the tick)
        const uint8_t mr = MlinkMrMode();
        if (mlinkHasB)
        {
          Radio.TXnb(mlinkPkt, true, mlinkPktB, SX12XX_Radio_All); // speed: A on primary, B on the second frequency
          return;
        }
        if (mr == MLINK_MR_REDUNDANCY)
          transmittingRadio = mlinkClear; // the same packet on both frequencies (the clear ones, with LBT)
        else if (isDualRadio() && transmittingRadio == SX12XX_Radio_All)
          transmittingRadio = Radio.GetStrongestReceivingRadio(); // off: one PA, the one the RX hears best
      }
#endif
      Radio.TXnb(mlinkPkt, false, mlinkPkt, transmittingRadio);
      return;
    }
    if (OtaIsMlink)
    {
      // SYNC (standard OTA8 layout + CRC in the first 13 bytes), zero-padded to the uplink window (see MlinkSyncPadLen)
      memset(mlinkPkt, 0, sizeof(mlinkPkt));
      memcpy(mlinkPkt, &otaPkt, OTA8_PACKET_SIZE);
      Radio.TxLen = MlinkSyncPadLen(); // fits this frame's uplink window
      Radio.TxCr = 0;
#if defined(BENCH_STATS)
      benchTxStartUs = micros();
      benchTxLen = Radio.TxLen;
#endif
      Radio.TXnb(mlinkPkt, false, mlinkPkt, transmittingRadio);
      return;
    }
#endif
    Radio.TXnb((uint8_t*)&otaPkt, false, (uint8_t*)&otaPkt, transmittingRadio);
  }
}

void ICACHE_RAM_ATTR nonceAdvance()
{
  OtaNonce++;
  if ((OtaNonce + 1) % ExpressLRS_currAirRate_Modparams->FHSShopInterval == 0)
  {
    ++FHSSptr;
  }
}

/*
 * Called as the TOCK timer ISR when there is a CRSF connection from the handset
 */
void ICACHE_RAM_ATTR timerCallback()
{
  /* If we are busy writing to EEPROM (committing config changes) then we just advance the nonces, i.e. no SPI traffic */
  if (commitInProgress)
  {
    nonceAdvance();
    return;
  }

  // Sync OpenTX to this point
  if (!(OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends))
  {
    handset->JustSentRFpacket();
  }

  // Do not transmit or advance FHSS/Nonce until in disconnected/connected state
  if (connectionState == awaitingModelId)
    return;

  // Tx Antenna Diversity
  if ((OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends == 0 || // Swicth with new packet data
      OtaNonce % ExpressLRS_currAirRate_Modparams->numOfSends == ExpressLRS_currAirRate_Modparams->numOfSends / 2) && // Swicth in the middle of DVDA sends
      TelemetryRcvPhase == ttrpTransmitting) // Only switch when transmitting.  A diversity rx will send tlm back on the best antenna.  So don't switch away from it.
  {
    switchDiversityAntennas();
  }

#if defined(MLINK)
  if (OtaIsMlink)
  {
    // Frame mode: every timer interval is one frame = our uplink, then the RX's downlink on the same channel.
    if (!InBindingMode)
    {
      OtaNonce++;
    }
    {
      // seamless rate switch announced in the last uplinks: this frame is the first at the new rate
      const int16_t sw = MlinkSwitchDue(OtaNonce);
      if (sw >= 0)
      {
        mlinkApplyRadioRate((uint8_t)sw);
        MlinkSelectRate((uint8_t)sw);
        hwTimer::updateInterval(ExpressLRS_currAirRate_Modparams->interval); // the next frame starts at the new length
      }
    }
    if (TelemetryRcvPhase == ttrpExpectingTelem && !LqTQly.currentIsSet())
      DynamicPower_TelemetryUpdate(DYNPOWER_UPDATE_MISSED);
#if defined(BENCH_STATS)
    benchFrames++;
    if (!LqTQly.currentIsSet()) benchFrameMiss++;
#endif
    linkStats.downlink_Link_quality = LqTQly.getLQ();
    LqTQly.inc();
    mlinkSlotsGot = 0;
    Radio.KeepOtherRadioIrq = MlinkMrMode() == MLINK_MR_SPEED; // speed: the second radio's packet is a different one
    // hop at the frame start (not after TX_DONE): the downlink of this frame must stay on the uplink's channel
    if (!InBindingMode && ExpressLRS_currAirRate_Modparams->FHSShopInterval &&
        (OtaNonce % ExpressLRS_currAirRate_Modparams->FHSShopInterval) == 0)
    {
      if (inGeminiMode() || FHSSuseDualBand)
      {
        // multi-radio: radio 1 on the primary frequency, radio 2 on the second one (the RX swaps its radios per hop)
        const uint32_t f = mlinkFreqReg(FHSSgetNextFreq());
        Radio.SetFrequencyReg(f, SX12XX_Radio_1, false);
        Radio.SetFrequencyReg(mlinkFreqReg(FHSSgetGeminiFreq()), SX12XX_Radio_2, false);
      }
      else
        Radio.SetFrequencyReg(mlinkFreqReg(FHSSgetNextFreq()), SX12XX_Radio_All, false);
      if (LbtIsEnabled)
      {
        // the CCA needs the radios listening on the new channel for the RSSI settle time (100..480 us by SF, the
        // check waits out the rest). Without this it read the old channel, or none.
        Radio.RXnb();
        LbtCcaTimerStart();
      }
    }
    TelemetryRcvPhase = ttrpTransmitting;
    SendRCdataToRF();
    return;
  }
#endif

  // Nonce advances on every timer tick
  if (!InBindingMode)
    OtaNonce++;

  // If HandleTLM has started Receive mode, TLM packet reception should begin shortly
  // Skip transmitting on this slot
  if (TelemetryRcvPhase == ttrpPreReceiveGap)
  {
    TelemetryRcvPhase = ttrpExpectingTelem;
#if defined(Regulatory_Domain_EU_CE_2400)
    // Use downlink LQ for LBT success ratio instead for EU/CE reg domain
    linkStats.downlink_Link_quality = LBTSuccessCalc.getLQ();
#else
    linkStats.downlink_Link_quality = LqTQly.getLQ();
#endif
    LqTQly.inc();
    return;
  }
  else if (TelemetryRcvPhase == ttrpExpectingTelem && !LqTQly.currentIsSet())
  {
    // Indicate no telemetry packet received to the DP system
    DynamicPower_TelemetryUpdate(DYNPOWER_UPDATE_MISSED);
  }

  TelemetryRcvPhase = ttrpTransmitting;

  SendRCdataToRF();
}

static void UARTdisconnected()
{
  hwTimer::stop();
  setConnectionState(noCrossfire);
  // Since not going from connected -> disconnected, set LQ=0 to make sure the handset knows we stopped TXing when it comes back
  linkStats.uplink_Link_quality = 0;
}

static void UARTconnected()
{
  webserverPreventAutoStart = true;
  rfModeLastChangedMS = millis(); // force syncspam on first packets

  // the stored rate is Normal mode's: never an MLINK rung (an older build may have stored one)
  auto index = adjustPacketRateForBaud(isMlinkRate(config.GetRate()) ? enumRatetoIndexSafe(RATE_LORA_2G4_250HZ) : config.GetRate());
  if (index < RATE_MAX)
    config.SetRate(index);
  if (connectionState == noCrossfire || connectionState < MODE_STATES)
  {
    // When CRSF first connects, always go into a brief delay before
    // starting to transmit, to make sure a ModelID update isn't coming
    // right behind it
    setConnectionState(awaitingModelId);
  }
  // But start the timer to get OpenTX sync going and a ModelID update sent
  hwTimer::resume();
}

void ResetPower()
{
  // Dynamic Power starts at MinPower unless armed
  // (user may be turning up the power while flying and dropping the power may compromise the link)
  if (config.GetDynamicPower())
  {
    if (!isArmed)
    {
      // if dynamic power enabled and not armed then set to MinPower
      POWERMGNT::setPower(MinPower);
    }
    else if (POWERMGNT::currPower() < config.GetPower())
    {
      // if the new config is a higher power then set it, otherwise leave it alone
      POWERMGNT::setPower((PowerLevels_e)config.GetPower());
    }
  }
  else
  {
    POWERMGNT::setPower((PowerLevels_e)config.GetPower());
  }
  // TLM interval is set on the next SYNC packet
}

static void ChangeRadioParams()
{
  ModelUpdatePending = false;
  ResetPower(); // Call before SetRFLinkRate(). The LR1121 Radio lib can now set the correct output power in Config().
#if defined(MLINK)
  MlinkMrRequest(txMultiRadioMode());
  // MLINK: a config change (power, multi-radio, model) leaves the rung alone, auto-rate owns it. LBT still follows
  // the power (on above 10 mW).
  if (OtaIsMlink && config.GetLinkMode() == TX_MAVLINK_MODE)
  {
    LbtEnableIfRequired();
    return;
  }
#endif
  SetRFLinkRate(txConfiguredRate());
  LbtEnableIfRequired();
}

void ModelUpdateReq()
{
  // Force synspam with the current rate parameters in case already have a connection established
  if (config.SetModelId(crsfTransmitter.modelId))
  {
    syncSpamCounter = syncSpamAmount;
    syncSpamCounterAfterRateChange = syncSpamAmountAfterRateChange;
    ModelUpdatePending = true;
  }

  devicesTriggerEvent(EVENT_MODEL_SELECTED);

  // Jump from awaitingModelId to transmitting to break the startup delay now
  // that the ModelID has been confirmed by the handset
  if (connectionState == awaitingModelId)
  {
    setConnectionState(disconnected);
  }
}

static void ConfigChangeCommit()
{
  // Write the uncommitted eeprom values (may block for a while)
  uint32_t changes = config.Commit();
  // Change params after the blocking finishes as a rate change will change the radio freq
  ChangeRadioParams();
  // Clear the commitInProgress flag so normal processing resumes
  commitInProgress = false;
  devicesTriggerEvent(changes);
}

static void CheckConfigChangePending()
{
  if (config.IsModified() || ModelUpdatePending)
  {
    // Keep transmitting sync packets until the spam counter runs out
    if (syncSpamCounter > 0)
      return;
#if defined(MLINK)
    // Wait for a pending seamless rate switch to finish so commitInProgress cannot skip its boundary.
    if (OtaIsMlink && MlinkPendingSwitch() >= 0)
      return;
#endif

    // wait until no longer transmitting
    while (busyTransmitting);
    // Set the commitInProgress flag to prevent any other RF SPI traffic during the commit from RX or scheduled TX
    commitInProgress = true;
    // If telemetry expected in the next interval, the radio was in RX mode
    // and will skip sending the next packet when the timer resumes.
    // Return to normal send mode because if the skipped packet happened
    // to be on the last slot of the FHSS the skip will prevent FHSS
    if (TelemetryRcvPhase != ttrpTransmitting)
    {
      Radio.SetTxIdleMode();
      TelemetryRcvPhase = ttrpTransmitting;
    }
    ConfigChangeCommit();
  }
}

bool ICACHE_RAM_ATTR RXdoneISR(SX12xxDriverCommon::rx_status const status)
{
  if (commitInProgress)
    return false;
  // busyTransmitting is required here to prevent accidental rxdone IRQs due to interference triggering RXdoneISR.
#if defined(MLINK)
  // multi-radio speed: the other slot's packet (B after A or A after B) is new data, not a diversity copy
  const bool mlinkOtherSlot = OtaIsMlink && !busyTransmitting && MlinkMrMode() == MLINK_MR_SPEED &&
                              !(mlinkSlotsGot & ((Radio.RXdataBuffer[0] & 0x10) ? 2 : 1));
#else
  const bool mlinkOtherSlot = false;
#endif
  if ((LqTQly.currentIsSet() && !mlinkOtherSlot) || busyTransmitting)
  {
#if defined(BENCH_STATS)
    if (busyTransmitting) benchRxdBusy++; else benchRxdSet++;
#endif
    return false; // Already received tlm, do not run ProcessDownlinkPacket() again.
  }

  LbtCcaTimerStart();
  const bool packetSuccessful = ProcessDownlinkPacket(status);
  return packetSuccessful;
}

#if defined(BENCH_STATS)
volatile uint32_t benchTxStartUs, benchTxLen;
volatile uint32_t benchToaUs[256];
#endif
void ICACHE_RAM_ATTR TXdoneISR()
{
#if defined(MLINK_BENCH_BURST)
  MlinkBenchBurstStop();
#endif
#if defined(BENCH_STATS)
  if (benchTxLen && benchTxLen < 256)
    benchToaUs[benchTxLen] = micros() - benchTxStartUs;
  benchTxLen = 0;
#endif
  if (!busyTransmitting)
  {
    return; // Already finished transmission and do not call HandleFHSS() a second time, which may hop the frequency!
  }
#if defined(MLINK)
  if (OtaIsMlink)
  {
    // frame mode: listen for the downlink for the rest of the frame, same channel (hop happens at the frame start)
    if (connectionState != awaitingModelId)
    {
      Radio.RXnb();
      TelemetryRcvPhase = ttrpExpectingTelem;
    }
    busyTransmitting = false;
    return;
  }
#endif

  if (connectionState != awaitingModelId)
  {
    const uint8_t modResult = (OtaNonce + 1) % ExpressLRS_currAirRate_Modparams->FHSShopInterval;

    // If TLM enabled and next packet is going to be telemetry, or in LBT mode, start listening to have a large receive window (time-wise)
    const bool nextIsTLM = ExpressLRS_currTlmDenom != 1 && ((OtaNonce + 1) % ExpressLRS_currTlmDenom) == 0;
    const bool doRx = nextIsTLM || LbtIsEnabled;

    // If the next packet should be on the next FHSS frequency, do the hop
    if (!InBindingMode && modResult == 0)
    {
      // Gemini mode
      // If using DualBand always set the correct frequency band to the radios.  The HighFreq/LowFreq Tx amp is set during config.
      if (inGeminiMode() || FHSSuseDualBand)
      {
        // Optimises the SPI traffic order.
        if (Radio.GetProcessingPacketRadio() == SX12XX_Radio_1)
        {
          const uint32_t freqRadio = FHSSgetNextFreq();
          Radio.SetFrequencyReg(FHSSgetGeminiFreq(), SX12XX_Radio_2, doRx);
          Radio.SetFrequencyReg(freqRadio, SX12XX_Radio_1, doRx);
        }
        else
        {
          Radio.SetFrequencyReg(FHSSgetNextFreq(), SX12XX_Radio_1, doRx);
          Radio.SetFrequencyReg(FHSSgetGeminiFreq(), SX12XX_Radio_2, doRx);
        }
      }
      else
      {
        Radio.SetFrequencyReg(FHSSgetNextFreq(), SX12XX_Radio_All, doRx);
      }
    }
    else if (doRx)
    {
      Radio.RXnb();
    }

    // If TLM enabled and next packet is going to be telemetry
    if (nextIsTLM)
    {
      TelemetryRcvPhase = ttrpPreReceiveGap;
    }
    else if (doRx)
    {
      LbtCcaTimerStart();
    }
  }
  busyTransmitting = false;
}

static void UpdateConnectDisconnectStatus()
{
  // Number of telemetry packets which can be lost in a row before going to disconnected state
  constexpr unsigned RX_LOSS_CNT = 5;
  // Must be at least 512ms and +2 to account for any rounding down and partial millis()
  const uint32_t msConnectionLostTimeout = std::max((uint32_t)512U,
    (uint32_t)ExpressLRS_currTlmDenom * ExpressLRS_currAirRate_Modparams->interval / (1000U / RX_LOSS_CNT)
    ) + 2U;
  // Capture the last before now so it will always be <= now
  const uint32_t lastTlmMillis = LastTLMpacketRecv_Ms;
  const uint32_t now = millis();
  if (lastTlmMillis && ((now - lastTlmMillis) <= msConnectionLostTimeout))
  {
    if (connectionState != connected)
    {
      DBGLN("got downlink conn");
      RxDisconnected_Ms = 0;
      setConnectionState(connected);

      apInputBuffer.flush();
      apOutputBuffer.flush();
      uartInputBuffer.flush();
    }
  }
  // If past RX_LOSS_CNT, or in awaitingModelId state for longer than DisconnectTimeoutMs, go to disconnected
  else if (connectionState == connected ||
    (connectionState == awaitingModelId && (now - rfModeLastChangedMS) > ExpressLRS_currAirRate_RFperfParams->DisconnectTimeoutMs))
  {
    setConnectionState(disconnected);
    RxDisconnected_Ms = now;
    connectionHasModelMatch = true;
  }
}

void clearOTAQueue()
{
    otaConnector.resetOutputQueue();
}

void SetSyncSpam()
{
  // Send sync spam if a UI device has requested to and the config has changed
  if (config.IsModified())
  {
    syncSpamCounter = syncSpamAmount;
    syncSpamCounterAfterRateChange = syncSpamAmountAfterRateChange;
  }
}

static void SendRxWiFiOverMSP()
{
  MSPDataPackage[0] = MSP_ELRS_SET_RX_WIFI_MODE;
#if defined(MLINK)
  if (OtaIsMlink)
  {
    MlinkCrsfSend(MSPDataPackage, 1); // the RX takes a 1-byte record as this command
    return;
  }
#endif
  DataUlSender.SetDataToTransmit(MSPDataPackage, 1);
}

static void CheckReadyToSend()
{
  if (RxWiFiReadyToSend)
  {
    RxWiFiReadyToSend = false;
    if (!isArmed)
    {
      SendRxWiFiOverMSP();
    }
  }
}

void SendUIDOverMSP()
{
  MSPDataPackage[0] = MSP_ELRS_BIND;
  memcpy(&MSPDataPackage[1], &UID[2], 4);
  BindingSendCount = 0;
  DataUlSender.ResetState();
  DataUlSender.SetDataToTransmit(MSPDataPackage, 5);
}

static void EnterBindingMode()
{
  if (InBindingMode)
      return;

  // Disable the TX timer and wait for any TX to complete
  hwTimer::stop();
  while (busyTransmitting);

  // Queue up sending the Master UID as MSP packets
  SendUIDOverMSP();

  // Binding uses 50Hz, and InvertIQ
  OtaCrcInitializer = OTA_VERSION_ID;
  OtaNonce = 0; // Lock the OtaNonce to prevent syncspam packets
  InBindingMode = true; // Set binding mode before SetRFLinkRate() for correct IQ

  // Start attempting to bind
  // Lock the RF rate and freq while binding
  SetRFLinkRate(enumRatetoIndexSafe(RATE_BINDING));

  // Start transmitting again
  hwTimer::resume();

  DBGLN("Entered binding mode at freq = %d", Radio.currFreq);
}

static void ExitBindingMode()
{
  if (!InBindingMode)
    return;

  DataUlSender.ResetState();

  // Reset CRCInit to UID-defined value
  OtaUpdateCrcInitFromUid();
  InBindingMode = false; // Clear binding mode before SetRFLinkRate() for correct IQ

  UARTconnected();

  SetRFLinkRate(txConfiguredRate()); //return to original rate

  DBGLN("Exiting binding mode");
}

void EnterBindingModeSafely()
{
  // TX can always enter binding mode safely as the function handles stopping the transmitter
  EnterBindingMode();
}

void ProcessMSPPacket(uint32_t now, mspPacket_t *packet)
{
#if defined(PLATFORM_ESP32)
  // Inspect packet for ELRS specific opcodes
  if (packet->function == MSP_SET_VTX_CONFIG)
  {
    if (packet->payload[0] < 48) // Standard 48 channel VTx table size e.g. A, B, E, F, R, L
    {
      config.SetVtxBand(packet->payload[0] / 8 + 1);
      config.SetVtxChannel(packet->payload[0] % 8);
    } else
    {
      return; // Packets containing frequency in MHz are not yet supported.
    }

    VtxTriggerSend();
  }
  else if (packet->function == MSP_ELRS_BACKPACK_SET_PTR)
  {
    processPanTiltRollPacket(now, packet);
  }
  if (packet->function == MSP_ELRS_GET_BACKPACK_VERSION)
  {
    memset(backpackVersion, 0, sizeof(backpackVersion));
    memcpy(backpackVersion, packet->payload, min((size_t)packet->payloadSize, sizeof(backpackVersion)-1));
  }
#endif
}

void ParseMSPData(uint8_t *buf, uint8_t size)
{
  for (uint8_t i = 0; i < size; ++i)
  {
    if (msp.processReceivedByte(buf[i]))
    {
      ProcessMSPPacket(millis(), msp.getReceivedPacket());
      msp.markPacketReceived();
    }
  }
}

static void HandleUARTout()
{
  if (firmwareOptions.is_airport)
  {
    auto size = apOutputBuffer.size();
    if (size)
    {
      uint8_t buf[size];
      apOutputBuffer.lock();
      apOutputBuffer.popBytes(buf, size);
      apOutputBuffer.unlock();
      TxUSB->write(buf, size);
    }
  }
}

static void HandleUARTin()
{
  if (firmwareOptions.is_airport)
  {
    auto size = std::min(apInputBuffer.free(), (uint16_t)TxUSB->available());
    if (size > 0)
    {
      uint8_t buf[size];
      size = TxUSB->readBytes(buf, size);
      if (connectionState != connected) feedUSB(buf, size);
      apInputBuffer.lock();
      apInputBuffer.pushBytes(buf, size);
      apInputBuffer.unlock();
    }
    return;
  }

  // USB serial input
  // If a mavlink packet is received on the USB input, automatically switch the link mode to and process as mavlink
  // Otherwise, USB serial data is processed as CRSF
  auto size = std::min(uartInputBuffer.free(), (uint16_t)TxUSB->available());
  if (size > 0)
  {
    uint8_t buf[size];
    size = TxUSB->readBytes(buf, size);
    if (connectionState > MODE_STATES) feedUSB(buf, size);

    // If the data is MAVLink, then auto change LinkMode and start the radio link
    // since the user might be operating the module as a standalone unit without a handset.
    if (connectionState == noCrossfire)
    {
      if (isThisAMavPacket(buf, size))
      {
        config.SetLinkMode(TX_MAVLINK_MODE);
        UARTconnected();
      }
    }
    if (config.GetLinkMode() == TX_MAVLINK_MODE)
    {
#if defined(MLINK)
      if (OtaIsMlink)
      {
        static MlinkMav mavUsb;
        mavUsb.parse(buf, size, [](const uint8_t *f, uint16_t fl) { MlinkSerialIn(f, fl); });
      }
      else
#endif
      {
      uartInputBuffer.lock();
      uartInputBuffer.pushBytes(buf, size);
      uartInputBuffer.unlock();
      }
    }
    else
    {
      crsfParser.processBytes(&usbConnector, buf, size);
    }
  }

  // Backpack serial input
  // Backpack will not switch modes, but will process data as mavlink if the link mode is already set to mavlink
  // Backpack serial data is ALSO always processed as backpack MSP
  if (BackpackOrLogStrm != TxUSB && BackpackOrLogStrm->available())
  {
    auto size = std::min(uartInputBuffer.free(), (uint16_t)BackpackOrLogStrm->available());
    if (size > 0)
    {
      uint8_t buf[size];
      BackpackOrLogStrm->readBytes(buf, size);

      // If the TX is in Mavlink mode, push the bytes into the fifo buffer
      if (config.GetLinkMode() == TX_MAVLINK_MODE)
      {
#if defined(MLINK)
        if (OtaIsMlink)
        {
          // Separate parser from TxUSB so interleaved USB + backpack MAVLink frames cannot corrupt each other.
          static MlinkMav mavBp;
          mavBp.parse(buf, size, [](const uint8_t *f, uint16_t fl) { MlinkSerialIn(f, fl); });
        }
        else
#endif
        {
        uartInputBuffer.lock();
        uartInputBuffer.pushBytes(buf, size);
        uartInputBuffer.unlock();
        }

        // The TX is in MAVLink mode and receiving data from the Backpack,
        // start the radio since the user might be operating the module as a standalone unit without a handset.
        if (connectionState == noCrossfire)
        {
          if (isThisAMavPacket(buf, size))
          {
            UARTconnected();
          }
        }
      }

      // Try to parse any MSP packets from the Backpack
      ParseMSPData(buf, size);
    }
  }

#if defined(MLINK)
  if (config.GetLinkMode() == TX_MAVLINK_MODE && !OtaIsMlink)
#else
  if (config.GetLinkMode() == TX_MAVLINK_MODE)
#endif
  {
    // Use DataUlSender for MAVLINK uplink data
    uint8_t *nextPayload = 0;
    uint8_t nextPlayloadSize = 0;
    uint16_t count = uartInputBuffer.size();
    if (count > 0 && !DataUlSender.IsActive())
    {
      count = std::min(count, (uint16_t)CRSF_PAYLOAD_SIZE_MAX);
      mavlinkSSBuffer[0] = MSP_ELRS_MAVLINK_TLM; // Used on RX to differentiate between std msp opcodes and mavlink
      mavlinkSSBuffer[1] = count;
      // Following n bytes are just raw mavlink
      uartInputBuffer.lock();
      uartInputBuffer.popBytes(mavlinkSSBuffer + CRSF_FRAME_NOT_COUNTED_BYTES, count);
      uartInputBuffer.unlock();
      nextPayload = mavlinkSSBuffer;
      nextPlayloadSize = count + CRSF_FRAME_NOT_COUNTED_BYTES;
      DataUlSender.SetDataToTransmit(nextPayload, nextPlayloadSize);
    }
  }
}

static void setupSerial()
{  /*
   * Setup the logging/backpack serial port, and the USB serial port.
   * This is always done because we need a place to send data even if there is no backpack!
   */

// Setup BackpackOrLogStrm
#if defined(PLATFORM_ESP32)
  Stream *serialPort;

  if(firmwareOptions.is_airport)
  {
    serialPort = new HardwareSerial(1);
    ((HardwareSerial *)serialPort)->begin(firmwareOptions.uart_baud, SERIAL_8N1, U0RXD_GPIO_NUM, U0TXD_GPIO_NUM);
  }
  else if (GPIO_PIN_DEBUG_RX != UNDEF_PIN && GPIO_PIN_DEBUG_TX != UNDEF_PIN)
  {
    serialPort = new HardwareSerial(1);
    ((HardwareSerial *)serialPort)->begin(BACKPACK_LOGGING_BAUD, SERIAL_8N1, GPIO_PIN_DEBUG_RX, GPIO_PIN_DEBUG_TX);
  }
  else
  {
    serialPort = new NullStream();
  }
#elif defined(PLATFORM_ESP8266)
  Stream *serialPort;
  if (GPIO_PIN_DEBUG_TX != UNDEF_PIN)
  {
    serialPort = new HardwareSerial(1);
    ((HardwareSerial*)serialPort)->begin(BACKPACK_LOGGING_BAUD, SERIAL_8N1, SERIAL_TX_ONLY, GPIO_PIN_DEBUG_TX);
  }
  else
  {
    serialPort = new NullStream();
  }
#endif
  BackpackOrLogStrm = serialPort;

// Setup TxUSB
#if defined(PLATFORM_ESP32_S3)
  // Because we have ARDUINO_USB_MODE enabled, we use USBSerial as the USB device.
  USBSerial.begin(firmwareOptions.uart_baud);
  TxUSB = &USBSerial;
#elif defined(PLATFORM_ESP32) && !defined(PLATFORM_ESP32_C3)
  if (GPIO_PIN_DEBUG_RX == U0RXD_GPIO_NUM && GPIO_PIN_DEBUG_TX == U0TXD_GPIO_NUM)
  {
    // The backpack or Airport is already assigned on UART0 (pins 3, 1)
    // This is also USB on modules that use DIPs
    // Set TxUSB to BackpackOrLogStrm so that data goes to the same place
    TxUSB = BackpackOrLogStrm;
  }
  else if (GPIO_PIN_RCSIGNAL_RX == U0RXD_GPIO_NUM && GPIO_PIN_RCSIGNAL_TX == U0TXD_GPIO_NUM)
  {
    // This is an internal module, or an external module configured with a relay.  Do not setup TxUSB.
    TxUSB = new NullStream();
  }
  else
  {
    // The backpack is on a separate UART to UART0
    // Set TxUSB to UART0 default pins so that we can access TxUSB and BackpackOrLogStrm independently
    TxUSB = new HardwareSerial(2);
    ((HardwareSerial *)TxUSB)->begin(firmwareOptions.uart_baud, SERIAL_8N1, U0RXD_GPIO_NUM, U0TXD_GPIO_NUM);
  }
#elif defined(PLATFORM_ESP8266)
  // ESP8266 has a single hardware UART (UART0). In AirPort mode there is no
  // CRSF handset (devHandset skips it), so dedicate UART0 to the transparent
  // AirPort serial. Leaving TxUSB as a NullStream here is why AirPort passes
  // zero bytes on an ESP8266 TX target.
  if (firmwareOptions.is_airport)
  {
    Serial.begin(firmwareOptions.uart_baud);
    TxUSB = &Serial;
  }
  else
  {
    TxUSB = new NullStream();
  }
#else
  TxUSB = new NullStream();
#endif
}

/**
 * Target-specific initialization code called early in setup()
 * Setup GPIOs or other hardware, config not yet loaded
 ***/
static void setupTarget()
{
#if defined(PLATFORM_ESP32)
  // arduino-espressif32 HardwareSerial's constructor for UART0 saves and attaches to GPIO 1 and 3, which
  // will reset any other use of them when begin() is actually called for UART0 by CRSFHandset/SerialIO.
  // Calling end() here, will call _uartDetachPins() on the underlying UART implementation so they won't
  // be saved later (fixed upstream, coming someday)
  Serial.end();
#endif

  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    pinMode(GPIO_PIN_ANT_CTRL, OUTPUT);
    digitalWrite(GPIO_PIN_ANT_CTRL, diversityAntennaState);
  }

  setupSerial();
  setupTargetCommon();
}

bool setupHardwareFromOptions()
{
  if (!options_init())
  {
    // Register the WiFi with the framework
    static device_affinity_t wifi_device[] = {
        {&WIFI_device, 1}
    };
    devicesRegister(wifi_device, ARRAY_SIZE(wifi_device));
    devicesInit();

    setConnectionState(hardwareUndefined);
    return false;
  }
  return true;
}

static void setupBindingFromConfig()
{
  if (firmwareOptions.hasUID)
  {
    memcpy(UID, firmwareOptions.uid, UID_LEN);
  }
  else
  {
#if defined(PLATFORM_ESP32)
    esp_read_mac(UID, ESP_MAC_WIFI_STA);
#else
    wifi_get_macaddr(STATION_IF, UID);
#endif
  }

  DBGLN("UID=(%u, %u, %u, %u, %u, %u)",
    UID[0], UID[1], UID[2], UID[3], UID[4], UID[5]);

  OtaUpdateCrcInitFromUid();
}


static void cyclePower()
{
  // Only change power if we are running normally
  if (connectionState < MODE_STATES)
  {
    PowerLevels_e curr = POWERMGNT::currPower();
    if (curr == POWERMGNT::getMaxPower())
    {
      POWERMGNT::setPower(POWERMGNT::getMinPower());
    }
    else
    {
      POWERMGNT::incPower();
    }
  }
}

static void checkSendLinkStatsToHandset(uint32_t now)
{
  if ((now - LinkStatsLastReported_Ms) > firmwareOptions.tlm_report_interval)
  {
    // If we have gone to disconnected state, keep sending the ghost linkstats for some time
    if (RxDisconnected_Ms)
    {
      constexpr uint32_t LOST_NOTIFICATION_MAX_DELAY_MS = 3000U;
      // Delay a variable amount based on the LQ. Lower LQ, lower time before we tell the handset what's up
      uint32_t TelemetryLostCalloutDelay_Ms = map(constrain(linkStats.uplink_Link_quality, 50, 100), 50, 100, 0, LOST_NOTIFICATION_MAX_DELAY_MS);
      if (now - RxDisconnected_Ms > TelemetryLostCalloutDelay_Ms)
      {
        RxDisconnected_Ms = 0;
        linkStats.uplink_Link_quality = 0;
      }
    }

    CRSF_MK_FRAME_T(crsfLinkStatistics_t) linkStatisticsFrame;
    crsfRouter.makeLinkStatisticsPacket(&linkStatisticsFrame.h);
    // the linkStats originates from the OTA connector so we don't send it back there.
    crsfRouter.deliverMessage(&otaConnector, &linkStatisticsFrame.h);
    sendCRSFTelemetryToBackpack((uint8_t *)&linkStatisticsFrame);
    LinkStatsLastReported_Ms = now;
  }
}

void setup()
{
  if (setupHardwareFromOptions())
  {
    setupTarget();
    // Register the devices with the framework
    devicesRegister(ui_devices, ARRAY_SIZE(ui_devices));
    // Initialise the devices
    devicesInit();
    DBGLN("Initialised devices");

    setupBindingFromConfig();
    FHSSrandomiseFHSSsequence(OtaGetUidSeed());

    Radio.RXdoneCallback = &RXdoneISR;
    Radio.TXdoneCallback = &TXdoneISR;

    if (!firmwareOptions.is_airport)
    {
      crsfTransmitter.begin();
      crsfRouter.addConnector(&otaConnector);
      crsfRouter.addEndpoint(&crsfTransmitter);
      crsfRouter.addConnector(&usbConnector);

      // When a CRSF handset is detected, it will add itself to the router
      handset->registerCallbacks(UARTconnected, firmwareOptions.is_airport ? nullptr : UARTdisconnected);
    }

    config.Load(); // Load the stored values from eeprom
#if defined(MLINK_FORCE_RATE)
    config.SetLinkMode(TX_MAVLINK_MODE); // bench: MAVLink link mode = MLINK
#endif

    Radio.currFreq = FHSSgetInitialFreq(); //set frequency first or an error will occur!!!
    #if defined(RADIO_SX127X)
    //Radio.currSyncWord = UID[3];
    #endif
    bool init_success;
    #if defined(USE_BLE_JOYSTICK)
    init_success = true; // No radio is attached with a joystick only module.  So we are going to fake success so that crsf, hwTimer etc are initiated below.
    #else
    if (GPIO_PIN_SCK != UNDEF_PIN)
    {
#if defined(RADIO_SX127X)
        //Radio.currSyncWord = UID[3];
        init_success = Radio.Begin();
#elif defined(RADIO_SX128X)
        init_success = Radio.Begin();
#elif defined(RADIO_LR1121)
        init_success = Radio.Begin(FHSSgetMinimumFreq(), FHSSgetMaximumFreq());
#elif defined(RADIO_LR2021)
        init_success = Radio.Begin(FHSSconfig->freq_center, FHSSconfigDualBand->freq_center);
#endif
    }
    else
    {
      // Assume BLE Joystick mode if no radio SCK pin
      init_success = true;
    }
    #endif

    if (!init_success)
    {
      setConnectionState(radioFailed);
    }
    else
    {
      DataDlReceiver.SetDataToReceive(CRSFinBuffer, sizeof(CRSFinBuffer));

      POWERMGNT::init();
      DynamicPower_Init();

      // Set the pkt rate, TLM ratio, and power from the stored eeprom values
      ChangeRadioParams();

      LbtCcaTimerStart();
      hwTimer::init(nullptr, timerCallback);
      setConnectionState(noCrossfire);
    }
  }
  else
  {
    // In the failure case we set the logging to the null logger so nothing crashes
    // if it decides to log something
    BackpackOrLogStrm = new NullStream();
    TxUSB = BackpackOrLogStrm;
  }

  registerButtonFunction(ACTION_BIND, EnterBindingMode);
  registerButtonFunction(ACTION_INCREASE_POWER, cyclePower);

  devicesStart();

  if (firmwareOptions.is_airport)
  {
    config.SetTlm(TLM_RATIO_1_2); // Force TLM ratio of 1:2 for balanced bi-dir link
    config.SetMotionMode(0); // Ensure motion detection is off
    UARTconnected();
  }
}

void loop()
{
  uint32_t now = millis();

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
      TxUSB->printf("#TX t=%lu cs=%d rate=%u lq=%u rssi=%d snr=%d mode=%u tlm=%u uartIn=%u\n", (unsigned long)now, (int)connectionState,
        (unsigned)ExpressLRS_currAirRate_Modparams->index, linkStats.downlink_Link_quality, linkStats.downlink_RSSI_1,
        linkStats.downlink_SNR, (unsigned)config.GetLinkMode(), (unsigned)ExpressLRS_currTlmDenom, uartInputBuffer.size());
      TxUSB->printf("#TXA ant=%u rssi1=%d rssi2=%d\n", (unsigned)config.GetAntennaMode(), (int)linkStats.downlink_RSSI_1, (int)linkStats.downlink_RSSI_2);
      TxUSB->printf("#TXL frames=%u miss=%u rxdSet=%u rxdBusy=%u lqraw=%u cnt=%u | ar pin=%d rssi=%d m=%d mUp=%d lq=%u good=%u bad=%u pend=%d ann=%u pwr=%u/%u/%u dyn=%u hold=%u path=%d full=%d\n",
        (unsigned)benchFrames, (unsigned)benchFrameMiss, (unsigned)benchRxdSet, (unsigned)benchRxdBusy, (unsigned)LqTQly.getLQRaw(),
        (unsigned)LqTQly.getCount(), (int)mlinkPinnedRate, (int)benchArRssi, (int)benchArMargin, (int)benchArUpMargin, (unsigned)benchArLq,
        (unsigned)benchArGood, (unsigned)benchArBad, (int)MlinkPendingSwitch(), (unsigned)benchArAnn,
        (unsigned)POWERMGNT::currPower(), (unsigned)config.GetPower(), (unsigned)POWERMGNT::getMaxPower(),
        (unsigned)config.GetDynamicPower(), (unsigned)MlinkDynPowerHoldDown(), (int)benchPathDb, (int)benchArFull);
#if defined(MLINK)
      if (mlinkEp)
        TxUSB->printf("#TXM fIn=%u fOut=%u fBad=%u strIn=%u strSent=%u sup=%u relIn=%u relOut=%u seg=%u retx=%u pTx=%u pRx=%u dMiss=%u relDropFull=%u txCum=%u rxCum=%u rxBm=%04x nextSeq=%u dup=%u\n", mlinkEp->st.framesIn, mlinkEp->st.framesOut, mlinkEp->st.framesBad, mlinkEp->st.strIn, mlinkEp->st.strSent, mlinkEp->st.strSuperseded, mlinkEp->st.relBytesIn, mlinkEp->st.relBytesOut, mlinkEp->st.segSent, mlinkEp->st.segRetx, mlinkEp->st.pktTx, mlinkEp->st.pktRx, mlinkEp->st.deltaMiss, mlinkEp->st.relDropFull, mlinkEp->st.dbgTxCum, mlinkEp->st.dbgRxCum, mlinkEp->st.dbgRxBm, mlinkEp->st.dbgNextSeq, mlinkEp->st.segDupRx);
            if (mlinkEp) TxUSB->printf("#TXZ fullRx=%u deltaRx=%u miss=%u lastMiss=%08x ackBitsRx=%u resets=%u sess=%02x peer=%02x acked=%u sres=%u\n", (unsigned)mlinkEp->st.dbgFullRx, (unsigned)mlinkEp->st.dbgDeltaRx, (unsigned)mlinkEp->st.deltaMiss, (unsigned)mlinkEp->st.dbgMissInfo, (unsigned)mlinkEp->st.dbgAckBits, (unsigned)mlinkEp->st.deltaResets, (unsigned)mlinkEp->sessMine(), (unsigned)mlinkEp->sessPeer(), (unsigned)mlinkEp->sessIsAcked(), (unsigned)mlinkEp->sessResets);
            { const MlinkSwStats w = MlinkSwitchStats(); TxUSB->printf("#TXW sched=%u ign=%u appl=%u pend=%d pn=%u nonce=%u\n", (unsigned)w.sched, (unsigned)w.ignored, (unsigned)w.applied, (int)w.pendRate, (unsigned)w.pendNonce, (unsigned)(OtaNonce & 0xFF)); }
            { TxUSB->printf("#TXT dl-after-ok n=%u avg=%u min=%u max=%u | dl-after-miss n=%u avg=%u min=%u max=%u\n", (unsigned)benchDlN[0], (unsigned)(benchDlN[0] ? benchDlSum[0] / benchDlN[0] : 0), (unsigned)benchDlMin[0], (unsigned)benchDlMax[0], (unsigned)benchDlN[1], (unsigned)(benchDlN[1] ? benchDlSum[1] / benchDlN[1] : 0), (unsigned)benchDlMin[1], (unsigned)benchDlMax[1]); }
            { const MlinkMrStats m = MlinkMrStatsGet(); TxUSB->printf("#MR mode=%u req=%u txB=%u rxB=%u gem=%u\n", (unsigned)m.mode, (unsigned)m.requested, (unsigned)m.txB, (unsigned)m.rxB, (unsigned)(inGeminiMode())); }
            { const MlinkPcrStats p = MlinkPcrStatsGet(); TxUSB->printf("#TXP txPlain=%u txLi=%u rxPlain=%u rxLi=%u toLi=%u lp=%u ll=%u li=%d probe=%u rxB=%u fbL=%u sM=%u slotA=%u slotD=%u rcvA=%u rcvD=%u cls=%u,%u,%u,%u,%u,%u,%u,%u dlIrq=%u dlCrc=%u dl13=%u\n", (unsigned)p.txPlain, (unsigned)p.txLi, (unsigned)p.rxPlain, (unsigned)p.rxLi, (unsigned)p.toLi, (unsigned)p.lossPlainPm, (unsigned)p.lossLiPm, (int)p.li, (unsigned)p.probeMs, (unsigned)p.rxBytes, (unsigned)p.fbLost, (unsigned)p.sentMiss, (unsigned)benchDlSlot[0], (unsigned)benchDlSlot[1], (unsigned)benchDlSlot[2], (unsigned)benchDlSlot[3], (unsigned)benchDlCls[0], (unsigned)benchDlCls[1], (unsigned)benchDlCls[2], (unsigned)benchDlCls[3], (unsigned)benchDlCls[4], (unsigned)benchDlCls[5], (unsigned)benchDlCls[6], (unsigned)benchDlCls[7], (unsigned)benchDlIrq, (unsigned)benchDlCrc, (unsigned)benchDlBadLen); }
#if defined(MLINK_BENCH_BURST)
            TxUSB->printf("#TXB bursts=%u us=%u\n", (unsigned)MlinkBenchBurstCount(), (unsigned)MlinkBenchBurstUs());
#endif
#endif
      TxUSB->printf("#TOA");
      for (int l = 13; l < 256; l++)
        if (benchToaUs[l])
          TxUSB->printf(" %d:%u", l, (unsigned)benchToaUs[l]);
      TxUSB->printf("\n");
    }
  }
#endif

  HandleUARTout(); // Only used for non-CRSF output

  #if defined(USE_BLE_JOYSTICK)
  if (connectionState != bleJoystick && connectionState != noCrossfire) // Wait until the correct crsf baud has been found
  {
      connectionState = bleJoystick;
  }
  #endif

  if (connectionState < MODE_STATES)
  {
    UpdateConnectDisconnectStatus();
#if defined(MLINK) && !defined(MLINK_SWITCH_TEST)
    {
      // a seamless rate switch (ISR) changes the frame interval without ChangeRadioParams: tell the handset, or it
      // keeps syncing its RC frames to the old rate (7 Hz RC on M20 after starting on M150)
      static uint32_t handsetIntervalUs = 0;
      const uint32_t iv = ExpressLRS_currAirRate_Modparams->interval * ExpressLRS_currAirRate_Modparams->numOfSends;
      if (OtaIsMlink && iv != handsetIntervalUs)
      {
        handsetIntervalUs = iv;
        handset->setPacketInterval(iv);
      }
      else if (!OtaIsMlink)
        handsetIntervalUs = 0;
    }
    mlinkAutoRate(millis());
    {
      // rendezvous: until MLINK_GRACE_MS after the last downlink the TX stays on its rung (the RX keeps hopping there
      // just as long), then both meet on the most robust rung, the TX from boot too. The RX never searches.
      // A pinned rate is re-applied by mlinkAutoRate once connected.
      // lastDl first: the radio ISR writes it, and a stamp newer than nowMs would wrap nowMs - lastDl to ~49 days
      const uint32_t lastDl = LastTLMpacketRecv_Ms;
      const uint32_t nowMs = millis();
      const uint8_t meet = mlinkRendezvousRate();
      static uint32_t rdvArmMs = 0;
      if (OtaIsMlink && connectionState == disconnected && ExpressLRS_currAirRate_Modparams->index != meet &&
          (lastDl == 0 || nowMs - lastDl > MLINK_GRACE_MS))
      {
        SetRFLinkRate(meet);
        // the TX hops before each uplink: start one step before the sync channel, so the very first frame is a SYNC
        // where the RX is parked (otherwise the first pass comes 80 hops later: 12 s at M150)
        const bool wasRun = hwTimer::running;
        if (wasRun) hwTimer::stop();
        FHSSsetCurrIndex(FHSSgetSequenceCount() - 1);
        OtaNonce = 0;
        if (wasRun) hwTimer::resume();
        rdvArmMs = nowMs;
      }
      else if (OtaIsMlink && connectionState == disconnected && ExpressLRS_currAirRate_Modparams->index == meet &&
               (lastDl == 0 || nowMs - lastDl > MLINK_GRACE_MS) && nowMs - rdvArmMs > MLINK_RDV_REARM_MS)
      {
        // On the meeting rung itself the grace period applies too: a link lost on M150 must not re-arm (new nonce,
        // jump to the sync channel) while the RX is still riding the fade out on the old hop schedule. Without the
        // grace check a stale rdvArmMs re-armed the moment the TX disconnected, so a 2 s fade on M150 cost a full
        // rendezvous, and a TX that came back mid-grace briefly linked to an RX on the wrong schedule.
        // still nobody: the first SYNC may have gone into the same fade. Visit the sync channel again (a SYNC at
        // least every MLINK_RDV_REARM_MS instead of once per FHSS cycle; 6 s keeps the sync channel's dwell near the
        // 0.4 s per 32 s hopping limit with ~50 ms SYNCs). Same start as a rate set: nonce 0, one hop before sync.
        const bool wasRun = hwTimer::running;
        if (wasRun) hwTimer::stop();
        FHSSsetCurrIndex(FHSSgetSequenceCount() - 1);
        OtaNonce = 0;
        if (wasRun) hwTimer::resume();
        rdvArmMs = nowMs;
      }
    }
#endif
#if defined(MLINK) && defined(MLINK_SWITCH_TEST)
    {
      // bench: flip between two MLINK rates every 10 s to exercise the seamless switch
      static uint32_t lastSwitchTest = 0;
      if (OtaIsMlink && connectionState == connected && millis() - lastSwitchTest > 10000 && MlinkPendingSwitch() < 0)
      {
        lastSwitchTest = millis();
        const uint8_t a = MLINK_SWITCH_TEST, b = MLINK_SWITCH_TEST_B;
        const uint8_t to = ExpressLRS_currAirRate_Modparams->index == a ? b : a;
        MlinkTxScheduleSwitch(to, OtaNonce, 8);
      }
    }
#endif
  }

  // Update UI devices
  devicesUpdate(now);

  // Not a device because it must be run on the loop core
  checkBackpackUpdate();
  checkRebootTime(now);

  executeDeferredFunction(micros());

  HandleUARTin();

  if (connectionState > MODE_STATES)
  {
    return;
  }

  CheckReadyToSend();
  CheckConfigChangePending();
#if defined(MLINK) && defined(Regulatory_Domain_EU_CE_2400)
  {
    // MLINK switches rate in the timer ISR; the LBT's RSSI settle time depends on the SF, so follow it from here
    static uint8_t lbtRate = 0xFF;
    if (OtaIsMlink && ExpressLRS_currAirRate_Modparams->index != lbtRate)
    {
      lbtRate = ExpressLRS_currAirRate_Modparams->index;
      LbtEnableIfRequired();
    }
  }
#endif
  DynamicPower_Update(now);
  VtxPitmodeSwitchUpdate();

  if (!firmwareOptions.is_airport)
  {
    checkSendLinkStatsToHandset(now);
#if defined(MLINK)
    if (OtaIsMlink && config.GetLinkMode() == TX_MAVLINK_MODE)
    {
      MlinkSerialDrain(TxUSB, TxUSB != BackpackOrLogStrm ? sendMAVLinkRawToBackpack : nullptr);
      // the RX's own CRSF (Lua parameters, device info) arrives on MLINK's reliable lane
      uint8_t cf[CRSF_MAX_PACKET_LEN];
      uint8_t cn;
      while ((cn = MlinkCrsfRecv(cf, sizeof(cf))) > 0)
      {
        if (cn >= CRSF_FRAME_NOT_COUNTED_BYTES + 2 && cn == cf[CRSF_TELEMETRY_LENGTH_INDEX] + CRSF_FRAME_NOT_COUNTED_BYTES)
        {
          crsfRouter.processMessage(&otaConnector, (crsf_header_t *)cf);
          sendCRSFTelemetryToBackpack(cf);
        }
      }
    }
#endif
    if (DataDlReceiver.HasFinishedData())
    {
      if (CRSFinBuffer[0] == CRSF_ADDRESS_USB)
      {
        if (config.GetLinkMode() == TX_MAVLINK_MODE)
        {
          const uint8_t count = CRSFinBuffer[CRSF_TELEMETRY_LENGTH_INDEX];
          // Convert to CRSF telemetry where we can and send to handset
          convert_mavlink_to_crsf_telem(CRSF_ADDRESS_RADIO_TRANSMITTER, CRSFinBuffer, count);
          // forward raw mavlink data to USB
          TxUSB->write(CRSFinBuffer + CRSF_FRAME_NOT_COUNTED_BYTES, count);
          // And to the backpack if we have one
          if (TxUSB != BackpackOrLogStrm)
          {
            sendMAVLinkTelemetryToBackpack(CRSFinBuffer);
          }
        }
      }
      else
      {
        // Send all other tlm to CRSF router
        crsfRouter.processMessage(&otaConnector, (crsf_header_t *)CRSFinBuffer);
        sendCRSFTelemetryToBackpack(CRSFinBuffer);
      }
      DataDlReceiver.Unlock();
    }
  }

  // only send Uplink data when binding is not active
  if (InBindingMode)
  {
#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
    // Send half of the bind packets on the 2.4GHz domain
    if (BindingSendCount == BindingSpamAmount / 2) {
      SetRFLinkRate(enumRatetoIndexSafe(RATE_DUALBAND_BINDING));
      // Increment BindingSendCount so that SetRFLinkRate is only called once.
      BindingSendCount++;
    }
#endif
    // exit bind mode if package after some repeats
    if (BindingSendCount > BindingSpamAmount) {
      ExitBindingMode();
    }
  }
  else if (!DataUlSender.IsActive())
  {
    otaConnector.pumpSender();
  }
}
