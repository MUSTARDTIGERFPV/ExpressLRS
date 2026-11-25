#pragma once
// Glue between MLINK and the ELRS TX/RX main loops (5.x MAVLink link prototype).
#include <cstdint>
#include "mlink.h"

#if defined(MLINK)

extern bool OtaIsMlink;          // current air rate is an MLINK rate (explicit-header, variable length)
extern MlinkEndpoint *mlinkEp;   // ground on TX, air on RX; nullptr until MlinkInit()

void MlinkInit(bool isGround);
// air parameters of the current rate, for per-length time on air (PFD normalisation)
void MlinkSetAirParams(uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t maxLen);
uint32_t MlinkToaUs(uint8_t len);
uint8_t MlinkMaxLen();

// CRC16 over len-2 bytes, seeded from the UID so other links' packets are rejected
void MlinkCrcSet(uint8_t *pkt, uint8_t len);
bool MlinkCrcOk(const uint8_t *pkt, uint8_t len);

// serial side, from the main loop (takes the lock in small pieces)
void MlinkSerialIn(const uint8_t *d, uint32_t n);
uint16_t MlinkSerialOut(uint8_t *d, uint16_t max);

// radio side, from ISRs
// TX: build an uplink. rcBlock = the 11-byte OTA8 RC block (byte 0 carries the packet type). Returns length.
uint8_t MlinkBuildUplink(uint8_t *pkt, const uint8_t *rcBlock);
// RX: build the downlink answer. linkStats4 = OTA_LinkStats_s. Returns length (never 13).
uint8_t MlinkBuildDownlink(uint8_t *pkt, const uint8_t *linkStats4);
void MlinkOnPacket(const uint8_t *pkt, uint8_t len);
uint32_t MlinkRelBacklog();

#endif
