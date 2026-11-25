import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# ---------- TX: measure real time on air per length (TXnb -> TX_DONE) ----------
T = 'src/tx_main.cpp'
rep(T, '''void ICACHE_RAM_ATTR TXdoneISR()
{
  if (!busyTransmitting)''', '''#if defined(BENCH_STATS)
volatile uint32_t benchTxStartUs, benchTxLen;
volatile uint32_t benchToaUs[256];
#endif
void ICACHE_RAM_ATTR TXdoneISR()
{
#if defined(BENCH_STATS)
  if (benchTxLen && benchTxLen < 256)
    benchToaUs[benchTxLen] = micros() - benchTxStartUs;
  benchTxLen = 0;
#endif
  if (!busyTransmitting)''')
rep(T, '''    if (mlinkLen)
    {
      Radio.TxLen = mlinkLen;''', '''    if (mlinkLen)
    {
#if defined(BENCH_STATS)
      benchTxStartUs = micros();
      benchTxLen = mlinkLen;
#endif
      Radio.TxLen = mlinkLen;''')
rep(T, '''    if (OtaIsMlink)
      Radio.TxLen = OTA8_PACKET_SIZE; // SYNC keeps its standard 13-byte form''', '''    if (OtaIsMlink)
    {
      Radio.TxLen = OTA8_PACKET_SIZE; // SYNC keeps its standard 13-byte form
#if defined(BENCH_STATS)
      benchTxStartUs = micros();
      benchTxLen = OTA8_PACKET_SIZE;
#endif
    }''')
rep(T, '''        linkStats.downlink_SNR, (unsigned)config.GetLinkMode(), (unsigned)ExpressLRS_currTlmDenom, uartInputBuffer.size());
    }''', '''        linkStats.downlink_SNR, (unsigned)config.GetLinkMode(), (unsigned)ExpressLRS_currTlmDenom, uartInputBuffer.size());
      TxUSB->printf("#TOA");
      for (int l = 13; l < 256; l++)
        if (benchToaUs[l])
          TxUSB->printf(" %d:%u", l, (unsigned)benchToaUs[l]);
      TxUSB->printf("\\n");
    }''')

# ---------- RX: packet counters, last length, PFD offset ----------
R = 'src/rx_main.cpp'
rep(R, '''bool ICACHE_RAM_ATTR ProcessRFPacket(SX12xxDriverCommon::rx_status const status)
{''', '''#if defined(BENCH_STATS)
volatile uint32_t benchRxHwFail, benchRxCrcFail, benchRxMlinkOk, benchRxStdOk, benchRxLastLen;
#endif
bool ICACHE_RAM_ATTR ProcessRFPacket(SX12xxDriverCommon::rx_status const status)
{
#if defined(BENCH_STATS)
    benchRxLastLen = Radio.RXdataLength;
    if (status != SX12xxDriverCommon::SX12XX_RX_OK)
        benchRxHwFail++;
#endif''')
rep(R, '''    {
        DBGVLN("CRC error");
        #if defined(DEBUG_RX_SCOREBOARD)''', '''    {
        DBGVLN("CRC error");
#if defined(BENCH_STATS)
        benchRxCrcFail++;
#endif
        #if defined(DEBUG_RX_SCOREBOARD)''')
rep(R, '''    PFDloop.extEvent(beginProcessing + slack);
''', '''    PFDloop.extEvent(beginProcessing + slack);
#if defined(BENCH_STATS) && defined(MLINK)
    if (isMlinkPkt) benchRxMlinkOk++; else benchRxStdOk++;
#endif
''')
rep(R, '''                linkStats.uplink_SNR, (unsigned)config.GetSerialProtocol(), (unsigned)ExpressLRS_currTlmDenom);
        }''', '''                linkStats.uplink_SNR, (unsigned)config.GetSerialProtocol(), (unsigned)ExpressLRS_currTlmDenom);
            SERIAL_PROTOCOL_TX.printf("#RXD mlinkOk=%u stdOk=%u crcFail=%u hwFail=%u lastLen=%u pfd=%d\\n", (unsigned)benchRxMlinkOk,
                (unsigned)benchRxStdOk, (unsigned)benchRxCrcFail, (unsigned)benchRxHwFail, (unsigned)benchRxLastLen, (int)PfdPrevRawOffset);
        }''')
