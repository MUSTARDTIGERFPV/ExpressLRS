#pragma once

#include "targets.h"
#include "SX1280_Regs.h"
#include "SX1280_hal.h"
#include "SX12xxDriverCommon.h"

#ifdef PLATFORM_ESP8266
#include <cstdint>
#endif

#define RADIO_SNR_SCALE 4 // Units for LastPacketSNRRaw

class SX1280Driver: public SX12xxDriverCommon
{
public:
#if defined(BENCH_STATS)
    volatile uint32_t benchTxTimeout = 0, benchTxCalls = 0, benchTxFromMode[8] = {};
#endif
    static SX1280Driver *instance;

    ////////////////Configuration Functions/////////////
    SX1280Driver();
    bool Begin();
    void End();
    void SetTxIdleMode() { SetMode(SX1280_MODE_FS, SX12XX_Radio_All); }; // set Idle mode used when switching from RX to TX
    void Config(uint8_t bw, uint8_t sf, uint8_t cr, uint32_t freq,
                uint8_t PreambleLength, bool InvertIQ, uint8_t PayloadLength,
                uint32_t flrcSyncWord, uint16_t flrcCrcSeed, RadioBandMod::Combined modulation);
    void SetFrequencyReg(uint32_t freq, SX12XX_Radio_Number_t radioNumber, bool doRx = false);
    // MLINK seamless rate switch: LoRa -> LoRa (explicit header) modulation change in place, keeps the frequency.
    // ISR-safe; leaves the radio in standby (follow with RXnb/TXnb).
    void ReconfigLoRaMlink(uint8_t bw, uint8_t sf, uint8_t cr, uint8_t preamble, uint8_t payloadLen);
    void SetOutputPower(int8_t power);
    void startCWTest(uint32_t freq, SX12XX_Radio_Number_t radioNumber);


    bool GetFrequencyErrorbool(SX12XX_Radio_Number_t radioNumber);
    bool FrequencyErrorAvailable() const { return modeSupportsFei && (LastPacketSNRRaw > 0); }

    void TXnb(uint8_t * data, bool sendGeminiBuffer, uint8_t * dataGemini, SX12XX_Radio_Number_t radioNumber);
    void RXnb();

    uint16_t GetIrqStatus(SX12XX_Radio_Number_t radioNumber);
    void ClearIrqStatus(uint16_t irqMask, SX12XX_Radio_Number_t radioNumber);

    bool GetRxBufferAddr(SX12XX_Radio_Number_t radioNumber, uint8_t *rxBufferAddr, uint8_t *rxLen = nullptr);
    int8_t GetRssiInst(SX12XX_Radio_Number_t radioNumber);
    void GetLastPacketStats();
    void CheckForSecondPacket();

#if defined(MLINK_BENCH_BURST)
    void BenchCwOn(SX12XX_Radio_Number_t r);   // CW on r's current frequency, PA on (other radio untouched)
    void BenchCwOff(SX12XX_Radio_Number_t r);  // back to FS, r's PA off
    void BenchSetPower(SX12XX_Radio_Number_t r, uint8_t raw); // raw SX1280 TX power 0..31 (-18..+13 dBm) on one radio
#endif
private:
    // constant used for no power change pending
    // must not be a valid power register value
    static constexpr uint8_t PWRPENDING_NONE = 0x7f;
    static constexpr uint8_t SX1280_TX_BUFFER_BASE = 0x00;
#if defined(MLINK)
    // MLINK is strictly half-duplex TDD: share the full 256 B FIFO so explicit-header packets > 128 B fit without wrap.
    static constexpr uint8_t SX1280_RX_BUFFER_BASE = 0x00;
#else
    static constexpr uint8_t SX1280_RX_BUFFER_BASE = 0x80;
#endif

    SX1280_RadioOperatingModes_t currOpmode;
    uint8_t packet_mode;
    bool modeSupportsFei;
    uint8_t lastPreamble = 12;
    uint8_t modSf = 0, modBw = 0, modCr = 0; // last LoRa modulation params (per-packet CR swaps cr for one TX)
    bool txCrSwapped = false;
    uint8_t pwrCurrent;
    uint8_t pwrPending;
    SX1280_RadioOperatingModes_t fallBackMode;

    void SetMode(SX1280_RadioOperatingModes_t OPmode, SX12XX_Radio_Number_t radioNumber);
    void SetFIFOaddr(uint8_t txBaseAddr, uint8_t rxBaseAddr);

    // LoRa functions
    void ConfigModParamsLoRa(uint8_t bw, uint8_t sf, uint8_t cr);
    void SetPacketParamsLoRa(uint8_t PreambleLength, SX1280_RadioLoRaPacketLengthsModes_t HeaderType,
                             uint8_t InvertIQ);
    // FLRC functions
    void ConfigModParamsFLRC(uint8_t bw, uint8_t cr, uint8_t bt=SX1280_FLRC_BT_0_5);
    void SetPacketParamsFLRC(uint8_t HeaderType,
                             uint8_t PreambleLength,
                             uint32_t syncWord,
                             uint16_t crcSeed,
                             uint8_t cr);

    void SetDioIrqParams(uint16_t irqMask,
                         uint16_t dio1Mask=SX1280_IRQ_RADIO_NONE,
                         uint16_t dio2Mask=SX1280_IRQ_RADIO_NONE,
                         uint16_t dio3Mask=SX1280_IRQ_RADIO_NONE);

    static void IsrCallback_1();
    static void IsrCallback_2();
    static void IsrCallback(SX12XX_Radio_Number_t radioNumber);
    bool RXnbISR(uint16_t irqStatus, SX12XX_Radio_Number_t radioNumber); // ISR for non-blocking RX routine
    void TXnbISR(); // ISR for non-blocking TX routine
    void CommitOutputPower();
};
