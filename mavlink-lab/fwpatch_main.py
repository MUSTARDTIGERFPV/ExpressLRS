import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from patch import rep

AIR_PARAMS = '''#if defined(MLINK)
    if (OtaIsMlink)
    {
        MlinkInit(%s);
        MlinkSetAirParams(ModParams->sf >> 4, ModParams->cr, ModParams->PreambleLen, ModParams->PayloadLength);
    }
#endif
'''

# ======================= RX =======================
R = 'src/rx_main.cpp'
rep(R, '#include "rx-serial/SerialMavlink.h"\n', '#include "rx-serial/SerialMavlink.h"\n#if defined(MLINK)\n#include "mlink_elrs.h"\n#endif\n')
rep(R, '    OtaUpdateSerializers(smWideOr8ch, ModParams->PayloadLength);\n',
       '    OtaUpdateSerializers(smWideOr8ch, ModParams->PayloadLength);\n' + AIR_PARAMS % 'false')
rep(R, '''    alreadyTLMresp = true;
    bool sendGeminiBuffer = false;
''', '''    alreadyTLMresp = true;
    bool sendGeminiBuffer = false;

#if defined(MLINK)
    if (OtaIsMlink)
    {
        WORD_ALIGNED_ATTR uint8_t mpkt[RXBuffSize];
        OTA_LinkStats_s ls;
        LinkStatsToOta(&ls);
        const uint8_t mlen = MlinkBuildDownlink(mpkt, (uint8_t *)&ls);
        SX12XX_Radio_Number_t r = isDualRadio() ? Radio.GetStrongestReceivingRadio() : SX12XX_Radio_1;
        if (config.GetForceTlmOff())
            r = SX12XX_Radio_NONE;
        Radio.TxLen = mlen;
        Radio.TXnb(mpkt, false, mpkt, r);
        return true;
    }
#endif
''')
rep(R, '''    if (!OtaValidatePacketCrc(otaPktPtr))
    {
        DBGVLN("CRC error");''', '''#if defined(MLINK)
    const bool isMlinkPkt = OtaIsMlink && Radio.RXdataLength != OTA8_PACKET_SIZE;
    if (isMlinkPkt ? !MlinkCrcOk(Radio.RXdataBuffer, Radio.RXdataLength) : !OtaValidatePacketCrc(otaPktPtr))
#else
    if (!OtaValidatePacketCrc(otaPktPtr))
#endif
    {
        DBGVLN("CRC error");''')
rep(R, '''    PFDloop.extEvent(beginProcessing + slack);
''', '''#if defined(MLINK)
    // variable-length packets end at different times: normalise to a max-length packet so the PFD sees the slot start
    if (OtaIsMlink)
        slack += (int32_t)MlinkToaUs(MlinkMaxLen()) - (int32_t)MlinkToaUs(Radio.RXdataLength);
#endif
    PFDloop.extEvent(beginProcessing + slack);
''')
rep(R, '''    switch (otaPktPtr->std.type)
    {
    case PACKET_TYPE_RCDATA: //Standard RC Data Packet''', '''#if defined(MLINK)
    if (isMlinkPkt)
    {
        Radio.hasSecondRadioGotData = false;
        if ((Radio.RXdataBuffer[0] & 0x03) == PACKET_TYPE_RCDATA)
            ProcessRfPacket_RC(otaPktPtr); // bytes 0..10 are an OTA8 RC block
        if (connectionState == connected)
            MlinkOnPacket(Radio.RXdataBuffer, Radio.RXdataLength);
    }
    else
#endif
    switch (otaPktPtr->std.type)
    {
    case PACKET_TYPE_RCDATA: //Standard RC Data Packet''')

# ======================= TX =======================
T = 'src/tx_main.cpp'
rep(T, '#include "MAVLink.h"\n', '#include "MAVLink.h"\n#if defined(MLINK)\n#include "mlink_elrs.h"\n#endif\n')
rep(T, '  OtaUpdateSerializers(newSwitchMode, ModParams->PayloadLength);\n',
       '  OtaUpdateSerializers(newSwitchMode, ModParams->PayloadLength);\n' + AIR_PARAMS % 'true')
rep(T, '''  WORD_ALIGNED_ATTR OTA_Packet_s otaPkt = {0};
  static uint8_t syncSlot;
''', '''  WORD_ALIGNED_ATTR OTA_Packet_s otaPkt = {0};
  static uint8_t syncSlot;
#if defined(MLINK)
  static WORD_ALIGNED_ATTR uint8_t mlinkPkt[RXBuffSize];
  uint8_t mlinkLen = 0;
#endif
''')
rep(T, '''  else
  {
    if (firmwareOptions.is_airport)
    {
      OtaPackAirportData(&otaPkt, &apInputBuffer);
    }
    else if ((NextPacketIsDataUl && DataUlSender.IsActive()) || dontSendChannelData)''', '''  else
  {
#if defined(MLINK)
    if (OtaIsMlink)
    {
      WORD_ALIGNED_ATTR OTA_Packet_s rc = {0};
      OtaPackChannelData(&rc, ChannelData, false);
      if (dontSendChannelData)
        rc.full.rc.packetType = PACKET_TYPE_DATA; // no fresh RC: the RX must not output channels
      mlinkLen = MlinkBuildUplink(mlinkPkt, (uint8_t *)&rc);
    }
    else
#endif
    if (firmwareOptions.is_airport)
    {
      OtaPackAirportData(&otaPkt, &apInputBuffer);
    }
    else if ((NextPacketIsDataUl && DataUlSender.IsActive()) || dontSendChannelData)''')
rep(T, '''  {
    Radio.TXnb((uint8_t*)&otaPkt, false, (uint8_t*)&otaPkt, transmittingRadio);
  }
}''', '''  {
#if defined(MLINK)
    if (mlinkLen)
    {
      Radio.TxLen = mlinkLen;
      Radio.TXnb(mlinkPkt, false, mlinkPkt, transmittingRadio);
      return;
    }
    if (OtaIsMlink)
      Radio.TxLen = OTA8_PACKET_SIZE; // SYNC keeps its standard 13-byte form
#endif
    Radio.TXnb((uint8_t*)&otaPkt, false, (uint8_t*)&otaPkt, transmittingRadio);
  }
}''')
rep(T, '''  OTA_Packet_s * const otaPktPtr = (OTA_Packet_s * const)Radio.RXdataBuffer;
  OTA_Packet_s * const otaPktPtrSecond = (OTA_Packet_s * const)Radio.RXdataBufferSecond;

  if (!OtaValidatePacketCrc(otaPktPtr))
  {
    DBGLN("TLM crc error");''', '''  OTA_Packet_s * const otaPktPtr = (OTA_Packet_s * const)Radio.RXdataBuffer;
  OTA_Packet_s * const otaPktPtrSecond = (OTA_Packet_s * const)Radio.RXdataBufferSecond;

#if defined(MLINK)
  if (OtaIsMlink)
  {
    uint8_t * const pkt = Radio.RXdataBuffer;
    const uint8_t len = Radio.RXdataLength;
    if (len == OTA8_PACKET_SIZE || !MlinkCrcOk(pkt, len))
      return false;
    LastTLMpacketRecv_Ms = millis();
    LqTQly.add();
    Radio.GetLastPacketStats();
    linkStats.downlink_SNR = SNR_DESCALE(Radio.LastPacketSNRRaw);
    linkStats.downlink_RSSI_1 = Radio.LastPacketRSSI;
    linkStats.downlink_RSSI_2 = Radio.LastPacketRSSI2;
    LinkStatsFromOta((OTA_LinkStats_s *)(pkt + 1));
    MlinkOnPacket(pkt, len);
    return true;
  }
#endif

  if (!OtaValidatePacketCrc(otaPktPtr))
  {
    DBGLN("TLM crc error");''')
rep(T, '''    if (config.GetLinkMode() == TX_MAVLINK_MODE)
    {
      uartInputBuffer.lock();
      uartInputBuffer.pushBytes(buf, size);
      uartInputBuffer.unlock();
    }
    else
    {
      crsfParser.processBytes(&usbConnector, buf, size);
    }''', '''    if (config.GetLinkMode() == TX_MAVLINK_MODE)
    {
#if defined(MLINK)
      if (OtaIsMlink)
        MlinkSerialIn(buf, size);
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
    }''')
rep(T, '''  if (config.GetLinkMode() == TX_MAVLINK_MODE)
  {
    // Use DataUlSender for MAVLINK uplink data''', '''#if defined(MLINK)
  if (config.GetLinkMode() == TX_MAVLINK_MODE && !OtaIsMlink)
#else
  if (config.GetLinkMode() == TX_MAVLINK_MODE)
#endif
  {
    // Use DataUlSender for MAVLINK uplink data''')
rep(T, '''    checkSendLinkStatsToHandset(now);
''', '''    checkSendLinkStatsToHandset(now);
#if defined(MLINK)
    if (OtaIsMlink && config.GetLinkMode() == TX_MAVLINK_MODE)
    {
      uint8_t mb[256];
      uint16_t mn;
      while ((mn = MlinkSerialOut(mb, sizeof(mb))) > 0)
        TxUSB->write(mb, mn);
    }
#endif
''')
rep(T, '''    config.Load(); // Load the stored values from eeprom
''', '''    config.Load(); // Load the stored values from eeprom
#if defined(MLINK_FORCE_RATE)
    config.SetRate(MLINK_FORCE_RATE);
    config.SetLinkMode(TX_MAVLINK_MODE);
#endif
''')

# ======================= SerialMavlink (RX) =======================
S = 'src/rx-serial/SerialMavlink.cpp'
rep(S, '#include "device.h"\n', '#include "device.h"\n#if defined(MLINK)\n#include "mlink_elrs.h"\n#endif\n')
rep(S, '''int SerialMavlink::getMaxSerialReadSize()
{
''', '''int SerialMavlink::getMaxSerialReadSize()
{
#if defined(MLINK)
    if (OtaIsMlink)
        return 256;
#endif
''')
rep(S, '''    if (connectionState == connected)
    {
        mavlinkInputBuffer.atomicPushBytes(bytes, size);
    }''', '''    if (connectionState == connected)
    {
#if defined(MLINK)
        if (OtaIsMlink)
        {
            MlinkSerialIn(bytes, size);
            return;
        }
#endif
        mavlinkInputBuffer.atomicPushBytes(bytes, size);
    }''')
rep(S, '''        uint8_t percentage_remaining = ((MAV_INPUT_BUF_LEN - mavlinkInputBuffer.size()) * 100) / MAV_INPUT_BUF_LEN;
''', '''        uint8_t percentage_remaining = ((MAV_INPUT_BUF_LEN - mavlinkInputBuffer.size()) * 100) / MAV_INPUT_BUF_LEN;
#if defined(MLINK)
        if (OtaIsMlink)
        {
            const uint32_t bl = MlinkRelBacklog();
            percentage_remaining = bl < 8192 ? 100 : bl < 20000 ? 75 : bl < 30000 ? 40 : 10;
        }
#endif
''')
rep(S, '''    auto size = mavlinkOutputBuffer.size();
    if (size == 0)''', '''#if defined(MLINK)
    if (OtaIsMlink)
    {
        uint8_t mb[256];
        uint16_t mn;
        while ((mn = MlinkSerialOut(mb, sizeof(mb))) > 0)
            _outputPort->write(mb, mn);
        return;
    }
#endif
    auto size = mavlinkOutputBuffer.size();
    if (size == 0)''')
rep(S, '''bool SerialMavlink::GetNextPayload(uint8_t* nextPayloadSize, uint8_t *payloadData)
{
''', '''bool SerialMavlink::GetNextPayload(uint8_t* nextPayloadSize, uint8_t *payloadData)
{
#if defined(MLINK)
    if (OtaIsMlink)
        return false;
#endif
''')
