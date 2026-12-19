#pragma once
// Glue between MLINK and the ELRS TX/RX main loops (5.x MAVLink link prototype).
#include <cstdint>
#include "mlink.h"

#if defined(MLINK)

extern bool OtaIsMlink;          // current air rate is an MLINK rate (explicit-header, variable length)
extern MlinkEndpoint *mlinkEp;   // ground on TX, air on RX; nullptr until MlinkInit()

void MlinkInit(bool isGround);
// multi-radio mode (see mlink_elrs.cpp): Off / Redundancy (Gemini) / Speed (two packets per slot)
#define MLINK_MR_OFF 0
#define MLINK_MR_REDUNDANCY 1
#define MLINK_MR_SPEED 2
#ifndef MLINK_MAX_AIR_LEN
#define MLINK_MAX_AIR_LEN 192
#endif
void MlinkMrInit(bool localDual);          // this end has two radios
void MlinkMrRequest(uint8_t mode);         // TX: the user's multi-radio setting (Lua)
void MlinkMrSetPeerDual(bool peerDual);    // TX: the RX reports two radios
uint8_t MlinkMrMode();                     // effective mode (Off unless both ends have two radios)
uint8_t MlinkMrRequested();
bool MlinkPeerSupports1625();              // TX: RX advertises 1625 kHz LoRa support (SX1280 only; false until heard)
void MlinkResetPeerCaps();                 // TX: clear peer capability flags on disconnect
struct MlinkMrStats { uint8_t mode, requested; uint32_t txB, rxB; };
MlinkMrStats MlinkMrStatsGet();
// air parameters of the current rate, for per-length time on air (PFD normalisation)
// tables for one MLINK rate (task context: float ToA); SetAirParams = prepare + select (rate setup)
void MlinkPrepareRate(uint8_t rateIdx, uint8_t enumRate, uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t maxLen, uint32_t frameUs, uint32_t bwHz);
void MlinkSetAirParams(uint8_t rateIdx, uint8_t enumRate, uint8_t sf, uint8_t crLi, uint8_t preamble, uint8_t maxLen, uint32_t frameUs, uint32_t bwHz);
void MlinkSelectRate(uint8_t rateIdx); // ISR-safe: switch tables to a prepared rate
uint32_t MlinkFrameUs();
uint32_t MlinkSymUs();
// rate switching: the TX schedules (loop context), both ends ask MlinkSwitchDue(nonce of the frame about to start)
bool MlinkTxScheduleSwitch(uint8_t rateIdx, uint32_t nonceNow, uint8_t inFrames);
int16_t MlinkSwitchDue(uint32_t nonce);
int16_t MlinkPendingSwitch();
void MlinkCancelSwitch(); // the link is gone, or a rate was set outside a switch: drop the pending one
// switch bookkeeping (bench): announcements scheduled / ignored (one already pending) / applied, and the pending one
struct MlinkSwStats { uint32_t sched, ignored, applied; int16_t pendRate; uint8_t pendNonce; };
MlinkSwStats MlinkSwitchStats();
// TX: a GCS-side 'pin rate' command (see MlinkEndpoint::localRateCmd): rate index, -1 = auto, -2 = none
int16_t MlinkTakeLocalRateCmd();
// TX bench: injected packet loss (COMMAND_LONG 31011 to component 68, param1 = %); true = drop this packet
bool MlinkInjectLoss();
#if defined(MLINK_BENCH_BURST)
// TX bench: arm a co-located burst for the uplink of len bytes about to be sent (call right before TXnb)
void MlinkBenchBurstArm(uint8_t len);
uint32_t MlinkBenchBurstCount();
void MlinkBenchBurstStop(); // TX done: an uplink burst ends with its packet
uint32_t MlinkBenchBurstUs();
#endif
uint8_t MlinkInjectedLossPct();
// frame mode: TX pads a SYNC to this length (and plans the next frame with the default grant)
uint8_t MlinkSyncPadLen();
// TX: the last uplink was no MLINK packet, a SYNC or nothing at all (LBT): its downlink's ack bit carries no feedback
// about our MLINK packets
bool MlinkLastUplinkNotMlink();
// TX: LBT kept this frame's uplink off the air
void MlinkTxSkipped();
// RX: PFD slack for a received uplink of rxLen bytes (tock lands just before the next uplink)
int32_t MlinkPfdSlackUs(uint8_t rxLen, bool plain);
// RX: at the tick, after sending the downlink: grant + tick offset (us after the tock) of the next frame
uint32_t MlinkRxNextTickOffsetUs();
uint32_t MlinkToaUs(uint8_t len, bool plain = false);
// per-packet CR: radio CR code for the packet just built (0 = the rate's configured CR); set Radio.TxCr to it
uint8_t MlinkPktCr();
struct MlinkPcrStats { uint32_t txPlain, txLi, rxPlain, rxLi, toLi; uint16_t lossPlainPm, lossLiPm; bool li; uint32_t probeMs, rxBytes, fbLost, sentMiss; };
MlinkPcrStats MlinkPcrStatsGet();
uint8_t MlinkMaxLen();
extern volatile uint32_t benchDlSlot[4], benchDlCls[8];

// CRC16 over len-2 bytes, seeded from the UID so other links' packets are rejected
void MlinkCrcSet(uint8_t *pkt, uint8_t len);
bool MlinkCrcOk(const uint8_t *pkt, uint8_t len);

// serial side, from the main loop (takes the lock in small pieces)
void MlinkSerialIn(const uint8_t *d, uint32_t n);
uint16_t MlinkSerialOut(uint8_t *d, uint16_t max);
class Print;
#if defined(BENCH_STATS)
bool MlinkSerialInFrame(); // true while MlinkSerialDrain has emitted part of a MAVLink frame
#endif
// MlinkSerialOut into a port without blocking loop(): only what the port takes right now. tap (optional) sees the
// same bytes (the TX's backpack copy).
void MlinkSerialDrain(Print *port, void (*tap)(const uint8_t *, uint16_t) = nullptr);
// the radios' own CRSF (RX Lua parameters, device info, MSP commands) over the reliable lane
bool MlinkCrsfSend(const uint8_t *frame, uint8_t len);
uint8_t MlinkCrsfRecv(uint8_t *frame, uint8_t max);

// Uplink byte 0. It starts as byte 0 of the OTA8 RC block: packetType bits 1..0, stubbornAck bit 2, uplinkPower
// bits 5..3, isHighAux bit 6, isArmed bit 7. MLINK uses bits 7..4 for its own flags (bit 7 plain CR, bits 6..5
// multi-radio mode, bit 4 slot B). The RC bits that must survive move down: isHighAux to bit 2, isArmed to bit 3.
// stubbornAck is free here (MLINK has its own ARQ, the RC block always packs it 0). uplinkPower does not fit and
// goes as 0. Without this, isHighAux was the multi-radio mode: the RX never got AUX6-9 and, in 16ch mode, never
// output a channel.
inline uint8_t MlinkRcByte0ToAir(uint8_t ota8Byte0)
{
    return (ota8Byte0 & 0x03) | ((ota8Byte0 >> 4) & 0x04) | ((ota8Byte0 >> 4) & 0x08);
}
inline uint8_t MlinkRcByte0FromAir(uint8_t airByte0)
{
    return (airByte0 & 0x03) | ((airByte0 & 0x04) << 4) | ((airByte0 & 0x08) << 4);
}

// radio side, from ISRs
// TX: build an uplink. rcBlock = the 11-byte OTA8 RC block (byte 0 carries the packet type). Returns length.
// multi-radio speed: also builds packet B into pktB (same length) and sets *hasB; send A on the primary frequency
uint8_t MlinkBuildUplink(uint8_t *pkt, const uint8_t *rcBlock, uint8_t *pktB = nullptr, bool *hasB = nullptr);
// RX: build the downlink answer. linkStats4 = OTA_LinkStats_s. Returns length (never 13).
uint8_t MlinkBuildDownlink(uint8_t *pkt, const uint8_t *linkStats4, uint8_t *pktB = nullptr, bool *hasB = nullptr);
void MlinkOnPacket(const uint8_t *pkt, uint8_t len);
// TX: short uplinks only (no data) while the link is down, so a tentative RX can lock on whole packets
void MlinkTxSetQuiet(bool quiet);
uint32_t MlinkRelBacklog();
// RX: flow gate toward the FC (queues RADIO_STATUS when due). rssi/remRssi as the stock RADIO_STATUS fills them
void MlinkFlowTick(uint8_t rssi, uint8_t remRssi);

#endif
