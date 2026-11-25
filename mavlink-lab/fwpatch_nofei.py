import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# Explicit header turns on the SX1280 frequency-error indication, which wakes up ELRS's RX frequency correction for the
# first time on SX1280. Keep it off for MLINK until its sign/scale is validated (suspected cause of SNR walking down).
rep('lib/SX1280Driver/SX1280.cpp', '''        explicitHeader = PayloadLength > 13;
        if (explicitHeader)
            packetLengthType = SX1280_LORA_PACKET_VARIABLE_LENGTH;
        SetPacketParamsLoRa(PreambleLength, packetLengthType, InvertIQ);''', '''        explicitHeader = PayloadLength > 13;
        if (explicitHeader)
            packetLengthType = SX1280_LORA_PACKET_VARIABLE_LENGTH;
        SetPacketParamsLoRa(PreambleLength, packetLengthType, InvertIQ);
#if !defined(MLINK_FEI)
        if (explicitHeader)
            modeSupportsFei = false;
#endif''')
