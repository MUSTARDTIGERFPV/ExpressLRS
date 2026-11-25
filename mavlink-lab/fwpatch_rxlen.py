import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# In explicit-header mode the packet-params length is also the RX maximum: put it back to the rate's max after every TX,
# otherwise a short telemetry answer leaves the radio unable to receive the next (longer) uplink.
rep('lib/SX1280Driver/SX1280.cpp', '''void ICACHE_RAM_ATTR SX1280Driver::TXnbISR()
{
    currOpmode = SX1280_MODE_FS; // radio goes to FS after TX''', '''void ICACHE_RAM_ATTR SX1280Driver::TXnbISR()
{
    currOpmode = SX1280_MODE_FS; // radio goes to FS after TX
    if (explicitHeader)
    {
        uint8_t pp[7] = {lastPreamble, SX1280_LORA_PACKET_VARIABLE_LENGTH, PayloadLength, SX1280_LORA_CRC_OFF,
                         (uint8_t)(IQinverted ? SX1280_LORA_IQ_INVERTED : SX1280_LORA_IQ_NORMAL), 0, 0};
        hal.WriteCommand(SX1280_RADIO_SET_PACKETPARAMS, pp, sizeof(pp), SX12XX_Radio_All);
    }''')
