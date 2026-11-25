#if defined(MLINK)
#include "mlink_elrs.h"
#include "mlink_toa.h"
// avoid OTA.h here (LDF): the two constants and the CRC seed are all MLINK needs
extern uint16_t OtaCrcInitializer;
#define PACKET_TYPE_LINKSTATS 0b00
#define OTA8_PACKET_SIZE 13U
#include <Arduino.h>
#include <new>
#include <cstdlib>

bool OtaIsMlink = false;
MlinkEndpoint *mlinkEp = nullptr;

static portMUX_TYPE mlinkMux = portMUX_INITIALIZER_UNLOCKED;
#define MLINK_LOCK() portENTER_CRITICAL_SAFE(&mlinkMux)
#define MLINK_UNLOCK() portEXIT_CRITICAL_SAFE(&mlinkMux)

static MlinkLora air{MlinkChip::SX128x, 6, 812500, 1, true, 12, true, false};
static uint8_t maxLen = 66;

void MlinkInit(bool isGround)
{
    // the endpoint's windows/tables rely on zeroed state (as static objects get on the host): calloc + placement new
    if (!mlinkEp)
        mlinkEp = new (calloc(1, sizeof(MlinkEndpoint))) MlinkEndpoint(isGround);
}

// time on air per packet length, filled in task context: the ISR may not touch the FPU on ESP32
static uint16_t toaTable[256];

void MlinkSetAirParams(uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t len)
{
    air.sf = sf;
    // SX1280 CR codes: 0x01..0x04 = 4/5..4/8, 0x05/0x06/0x07 = LI 4/5, 4/6, 4/8
    air.longInterleave = crLi >= 0x05;
    air.cr = crLi == 0x07 ? 4 : crLi == 0x06 ? 2 : crLi == 0x05 ? 1 : crLi;
    air.preamble = preamble;
    maxLen = len;
    for (uint16_t l = 0; l < 256; l++)
        toaTable[l] = (uint16_t)mlinkToaUs(air, l);
}

uint32_t ICACHE_RAM_ATTR MlinkToaUs(uint8_t len) { return toaTable[len]; }
uint8_t MlinkMaxLen() { return maxLen; }

void ICACHE_RAM_ATTR MlinkCrcSet(uint8_t *pkt, uint8_t len)
{
    uint16_t c = MlinkMav::crc(pkt, len - 2, OtaCrcInitializer ^ 0x4D4C);
    pkt[len - 2] = c & 0xFF;
    pkt[len - 1] = c >> 8;
}

bool ICACHE_RAM_ATTR MlinkCrcOk(const uint8_t *pkt, uint8_t len)
{
    if (len < 4)
        return false;
    uint16_t c = MlinkMav::crc(pkt, len - 2, OtaCrcInitializer ^ 0x4D4C);
    return pkt[len - 2] == (c & 0xFF) && pkt[len - 1] == (c >> 8);
}

void MlinkSerialIn(const uint8_t *d, uint32_t n)
{
    if (!mlinkEp)
        return;
    const uint32_t now = millis();
    // small pieces so a radio ISR never waits long for the lock
    for (uint32_t i = 0; i < n; i += 32)
    {
        uint32_t k = n - i < 32 ? n - i : 32;
        MLINK_LOCK();
        mlinkEp->ingress(d + i, k, now);
        MLINK_UNLOCK();
    }
}

uint16_t MlinkSerialOut(uint8_t *d, uint16_t max)
{
    if (!mlinkEp)
        return 0;
    MLINK_LOCK();
    uint16_t n = mlinkEp->egressRead(d, max);
    MLINK_UNLOCK();
    return n;
}

uint8_t ICACHE_RAM_ATTR MlinkBuildUplink(uint8_t *pkt, const uint8_t *rcBlock)
{
    memcpy(pkt, rcBlock, 11);
    MLINK_LOCK();
    uint16_t len = mlinkEp->buildPacket(pkt, maxLen, millis(), maxLen);
    MLINK_UNLOCK();
    MlinkCrcSet(pkt, len);
    return (uint8_t)len;
}

uint8_t ICACHE_RAM_ATTR MlinkBuildDownlink(uint8_t *pkt, const uint8_t *linkStats4)
{
    pkt[0] = PACKET_TYPE_LINKSTATS | 0x80; // marker bit: MLINK downlink
    memcpy(pkt + 1, linkStats4, 4);
    MLINK_LOCK();
    uint16_t len = mlinkEp->buildPacket(pkt, maxLen, millis());
    MLINK_UNLOCK();
    if (len == OTA8_PACKET_SIZE)
    {
        // 13 B means "standard ELRS packet" on the air; pad with an END chunk
        pkt[len - 2] = MLINK_CHUNK_END;
        len++;
    }
    MlinkCrcSet(pkt, len);
    return (uint8_t)len;
}

void ICACHE_RAM_ATTR MlinkOnPacket(const uint8_t *pkt, uint8_t len)
{
    MLINK_LOCK();
    mlinkEp->onPacket(pkt, len, millis());
    MLINK_UNLOCK();
}

uint32_t MlinkRelBacklog()
{
    MLINK_LOCK();
    uint32_t b = mlinkEp ? mlinkEp->relBacklog() : 0;
    MLINK_UNLOCK();
    return b;
}
#endif
