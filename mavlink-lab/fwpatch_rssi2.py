import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

rep('src/tx_main.cpp', '''      TxUSB->printf("#TOA");''', '''      TxUSB->printf("#TXA ant=%u rssi1=%d rssi2=%d\\n", (unsigned)config.GetAntennaMode(), (int)linkStats.downlink_RSSI_1, (int)linkStats.downlink_RSSI_2);
      TxUSB->printf("#TOA");''')
rep('src/rx_main.cpp', '''            SERIAL_PROTOCOL_TX.printf("#RXH irq=%u''', '''            SERIAL_PROTOCOL_TX.printf("#RXA rssi1=%d rssi2=%d ant=%u\\n", (int)(int8_t)linkStats.uplink_RSSI_1, (int)(int8_t)linkStats.uplink_RSSI_2, (unsigned)linkStats.active_antenna);
            SERIAL_PROTOCOL_TX.printf("#RXH irq=%u''')
