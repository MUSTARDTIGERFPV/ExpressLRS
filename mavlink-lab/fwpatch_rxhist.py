import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

R = 'src/rx_main.cpp'
rep(R, '''volatile uint32_t benchRxHwFail, benchRxCrcFail, benchRxMlinkOk, benchRxStdOk, benchRxLastLen;
#endif''', '''volatile uint32_t benchRxHwFail, benchRxCrcFail, benchRxMlinkOk, benchRxStdOk, benchRxLastLen;
volatile uint32_t benchRxIrq, benchRxLenHist[9], benchRxEarly; // every RX_DONE, by length/8; early = skipped (LQ set)
#endif''')
rep(R, '''bool ICACHE_RAM_ATTR RXdoneISR(SX12xxDriverCommon::rx_status const status)
{
    if (LQCalc.currentIsSet() && connectionState == connected)
    {''', '''bool ICACHE_RAM_ATTR RXdoneISR(SX12xxDriverCommon::rx_status const status)
{
#if defined(BENCH_STATS)
    benchRxIrq++;
    benchRxLenHist[Radio.RXdataLength / 8 < 8 ? Radio.RXdataLength / 8 : 8]++;
#endif
    if (LQCalc.currentIsSet() && connectionState == connected)
    {
#if defined(BENCH_STATS)
        benchRxEarly++;
#endif''')
rep(R, '''(unsigned)benchRxStdOk, (unsigned)benchRxCrcFail, (unsigned)benchRxHwFail, (unsigned)benchRxLastLen, (int)PfdPrevRawOffset);''',
'''(unsigned)benchRxStdOk, (unsigned)benchRxCrcFail, (unsigned)benchRxHwFail, (unsigned)benchRxLastLen, (int)PfdPrevRawOffset);
            SERIAL_PROTOCOL_TX.printf("#RXH irq=%u early=%u len/8: %u %u %u %u %u %u %u %u %u nonce=%u fhss=%u\\n", (unsigned)benchRxIrq, (unsigned)benchRxEarly,
                (unsigned)benchRxLenHist[0], (unsigned)benchRxLenHist[1], (unsigned)benchRxLenHist[2], (unsigned)benchRxLenHist[3],
                (unsigned)benchRxLenHist[4], (unsigned)benchRxLenHist[5], (unsigned)benchRxLenHist[6], (unsigned)benchRxLenHist[7],
                (unsigned)benchRxLenHist[8], (unsigned)OtaNonce, (unsigned)FHSSgetCurrIndex());''')
