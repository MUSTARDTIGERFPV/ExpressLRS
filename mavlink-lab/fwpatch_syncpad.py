import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

# SYNC starts the RX timer. A 13-byte SYNC ends ~6.7 ms before a max-length MLINK packet, half a slot of phase error the
# PFD can't pull in before RxLockTimeout. Pad SYNC to the rate's max length so it ends where every normalised packet does.
T = 'src/tx_main.cpp'
rep(T, '''    if (OtaIsMlink)
    {
      Radio.TxLen = OTA8_PACKET_SIZE; // SYNC keeps its standard 13-byte form
#if defined(BENCH_STATS)
      benchTxStartUs = micros();
      benchTxLen = OTA8_PACKET_SIZE;
#endif
    }''', '''    if (OtaIsMlink)
    {
      // SYNC (standard OTA8 layout + CRC in the first 13 bytes), zero-padded to the max length
      memset(mlinkPkt, 0, sizeof(mlinkPkt));
      memcpy(mlinkPkt, &otaPkt, OTA8_PACKET_SIZE);
      Radio.TxLen = MlinkMaxLen();
#if defined(BENCH_STATS)
      benchTxStartUs = micros();
      benchTxLen = Radio.TxLen;
#endif
      Radio.TXnb(mlinkPkt, false, mlinkPkt, transmittingRadio);
      return;
    }''')

R = 'src/rx_main.cpp'
rep(R, '''    const bool isMlinkPkt = OtaIsMlink && Radio.RXdataLength != OTA8_PACKET_SIZE;''',
       '''    // MLINK: anything that is not a (padded) SYNC is an MLINK packet; SYNC keeps the OTA8 layout in its first 13 bytes
    const bool isMlinkPkt = OtaIsMlink && (Radio.RXdataBuffer[0] & 0x03) != PACKET_TYPE_SYNC;''')
