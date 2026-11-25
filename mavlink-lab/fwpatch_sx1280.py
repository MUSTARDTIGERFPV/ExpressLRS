import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# buffers big enough for MLINK packets, actual RX length, per-packet TX length
rep('lib/SX12xxDriverCommon/SX12xxDriverCommon.h', '''    #define RXBuffSize 16
    WORD_ALIGNED_ATTR uint8_t RXdataBuffer[RXBuffSize];
    WORD_ALIGNED_ATTR uint8_t RXdataBufferSecond[RXBuffSize];
''', '''#if defined(MLINK)
    #define RXBuffSize 128
#else
    #define RXBuffSize 16
#endif
    WORD_ALIGNED_ATTR uint8_t RXdataBuffer[RXBuffSize];
    WORD_ALIGNED_ATTR uint8_t RXdataBufferSecond[RXBuffSize];
    uint8_t RXdataLength = 0;       // explicit-header modes: length of the last packet in RXdataBuffer
    uint8_t RXdataLengthSecond = 0;
    uint8_t TxLen = 0;              // explicit-header modes: length of the next TXnb (0 = PayloadLength), one-shot
    bool explicitHeader = false;
''')

# Config: explicit header when the rate's PayloadLength is larger than any fixed ELRS packet
rep('lib/SX1280Driver/SX1280.cpp', '''        SX1280_RadioLoRaPacketLengthsModes_t packetLengthType = SX1280_LORA_PACKET_FIXED_LENGTH;
#endif
''', '''        SX1280_RadioLoRaPacketLengthsModes_t packetLengthType = SX1280_LORA_PACKET_FIXED_LENGTH;
#endif
        explicitHeader = PayloadLength > 13;
        if (explicitHeader)
            packetLengthType = SX1280_LORA_PACKET_VARIABLE_LENGTH;
''')
rep('lib/SX1280Driver/SX1280.cpp', '''    const uint8_t mode = RadioBandMod::isFLRC(modulation) ? SX1280_PACKET_TYPE_FLRC : SX1280_PACKET_TYPE_LORA;
''', '''    const uint8_t mode = RadioBandMod::isFLRC(modulation) ? SX1280_PACKET_TYPE_FLRC : SX1280_PACKET_TYPE_LORA;
    explicitHeader = false;
''')

# TX: set the packet length for this transmission
rep('lib/SX1280Driver/SX1280.cpp', '''    RFAMP.TXenable(radioNumber); // do first to allow PA stablise
    if (sendGeminiBuffer)
    {
        hal.WriteBuffer(SX1280_TX_BUFFER_BASE, data, PayloadLength, SX12XX_Radio_1);
        hal.WriteBuffer(SX1280_TX_BUFFER_BASE, dataGemini, PayloadLength, SX12XX_Radio_2);
    }
    else
    {
        hal.WriteBuffer(SX1280_TX_BUFFER_BASE, data, PayloadLength, radioNumber);
    }
''', '''    RFAMP.TXenable(radioNumber); // do first to allow PA stablise
    uint8_t txLen = PayloadLength;
    if (explicitHeader)
    {
        txLen = TxLen ? TxLen : PayloadLength;
        TxLen = 0;
        uint8_t pp[7] = {lastPreamble, SX1280_LORA_PACKET_VARIABLE_LENGTH, txLen, SX1280_LORA_CRC_OFF,
                         (uint8_t)(IQinverted ? SX1280_LORA_IQ_INVERTED : SX1280_LORA_IQ_NORMAL), 0, 0};
        hal.WriteCommand(SX1280_RADIO_SET_PACKETPARAMS, pp, sizeof(pp), radioNumber);
    }
    if (sendGeminiBuffer)
    {
        hal.WriteBuffer(SX1280_TX_BUFFER_BASE, data, txLen, SX12XX_Radio_1);
        hal.WriteBuffer(SX1280_TX_BUFFER_BASE, dataGemini, txLen, SX12XX_Radio_2);
    }
    else
    {
        hal.WriteBuffer(SX1280_TX_BUFFER_BASE, data, txLen, radioNumber);
    }
''')
rep('lib/SX1280Driver/SX1280.cpp', '''void SX1280Driver::SetPacketParamsLoRa(uint8_t PreambleLength, SX1280_RadioLoRaPacketLengthsModes_t HeaderType, uint8_t InvertIQ)
{
    uint8_t buf[7];
''', '''void SX1280Driver::SetPacketParamsLoRa(uint8_t PreambleLength, SX1280_RadioLoRaPacketLengthsModes_t HeaderType, uint8_t InvertIQ)
{
    uint8_t buf[7];
    lastPreamble = PreambleLength;
''')

# RX: read the received length in explicit mode
rep('lib/SX1280Driver/SX1280.cpp', '''        uint8_t FIFOaddr = 0;
        if (!GetRxBufferAddr(radioNumber, &FIFOaddr))
        {
            return false;
        }
        hal.ReadBuffer(FIFOaddr, RXdataBuffer, PayloadLength, radioNumber);
''', '''        uint8_t FIFOaddr = 0;
        if (!GetRxBufferAddr(radioNumber, &FIFOaddr, &RXdataLength))
        {
            return false;
        }
        hal.ReadBuffer(FIFOaddr, RXdataBuffer, RXdataLength, radioNumber);
''')
rep('lib/SX1280Driver/SX1280.cpp', '''bool ICACHE_RAM_ATTR SX1280Driver::GetRxBufferAddr(SX12XX_Radio_Number_t radioNumber, uint8_t *rxBufferAddr)
{
    WORD_ALIGNED_ATTR uint8_t status[2] = {0};
    const auto chipStatus = hal.ReadCommand(SX1280_RADIO_GET_RXBUFFERSTATUS, status, 2, radioNumber);

    *rxBufferAddr = status[1];
''', '''bool ICACHE_RAM_ATTR SX1280Driver::GetRxBufferAddr(SX12XX_Radio_Number_t radioNumber, uint8_t *rxBufferAddr, uint8_t *rxLen)
{
    WORD_ALIGNED_ATTR uint8_t status[2] = {0};
    const auto chipStatus = hal.ReadCommand(SX1280_RADIO_GET_RXBUFFERSTATUS, status, 2, radioNumber);

    *rxBufferAddr = status[1];
    if (rxLen)
    {
        uint8_t l = explicitHeader ? status[0] : PayloadLength;
        *rxLen = l > RXBuffSize ? RXBuffSize : l;
    }
''')
rep('lib/SX1280Driver/SX1280.cpp', '''                if (GetRxBufferAddr(radio[secondRadioIdx], &FIFOaddr))
                {
                    hal.ReadBuffer(FIFOaddr, RXdataBufferSecond, PayloadLength, radio[secondRadioIdx]);''',
'''                if (GetRxBufferAddr(radio[secondRadioIdx], &FIFOaddr, &RXdataLengthSecond))
                {
                    hal.ReadBuffer(FIFOaddr, RXdataBufferSecond, RXdataLengthSecond, radio[secondRadioIdx]);''')
rep('lib/SX1280Driver/SX1280.h', '    bool modeSupportsFei;\n', '    bool modeSupportsFei;\n    uint8_t lastPreamble = 12;\n')
