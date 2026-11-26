# MLINK roadmap and UX decisions

## UX decisions (Frank, 2026-11-26)
- Stock MAVLink mode is removed. Link Mode = MAVLink (set by hand, or automatically when MAVLink arrives on the TX
  UART) puts the link in MLINK.
- In MLINK the rate is automatic only. No Packet Rate item in Lua, not even read-only (Lua doesn't refresh); the
  current rung goes out in CRSF link-stats telemetry, which handsets and OSDs already show.
- Lua gets one MLINK item: Multi-radio = Off / Redundancy / Speed, saved in config, shown on dual-radio TXes only.
- Items MLINK ignores are hidden in MLINK: Packet Rate, Antenna Mode, Switch Mode, Telemetry Ratio.
- The TX never sets the RX's serial protocol. Decided on purpose: changing what an RX sends to the FC from the
  handset can take RC away from an FC expecting CRSF. The user sets the RX protocol themselves.
- Start-up / reconnect (2026-11-26, built): both ends stay on their rung for MLINK_GRACE_MS (4 s) after the last
  packet, then meet on the most robust rung (M150). The RX never searches: a MAVLink RX parks there, also at boot.
  The TX enters the meeting rung one hop before the sync channel (its first frame is a SYNC) and repeats that every
  6 s while nobody answers. Auto-rate then jumps straight to the fastest rung with margin.
- Stock ELRS switches the RX's serial protocol from every SYNC (otaProtocol). Frank dislikes it (error-prone):
  remove it in MLINK and leave the protocol to the user.

## Roadmap
- Remove the SYNC-driven RX serial-protocol switch (see UX decisions).
- Optional fast rendezvous rung "MR" (M150 modulation, 80 ms frame, 23 B max uplink): sync pass every 6.4 s instead
  of 12 s and ~2x faster RX lock. Worth ~1 s now that the TX starts and re-arms on the sync channel.
- **Dynamic power vs auto-rate ordering.** Two automatic knobs must not fight. Rule to implement: when the link
  weakens, power goes up to its limit before the rate steps down; when it strengthens, the rate steps up before
  power comes down.
- Fleet: LR1121 / LR2021 at 2.4 GHz (rate rows, per-packet CR switch, mixed-CR decode check, ToA check, SPIEx
  64-byte chunking for every driver). Sub-GHz ladder: SF7-SF9 / 500 kHz all chips, SF5-SF6 LR-only.
- GFSK top rung (all chips; SX127x 64-byte FSK FIFO needs mid-packet refill). Not modelled yet.
- X-band / dual-band (LR1121).
- Patch the ArduPilot 4.7.3 FTP hang (see NIGHT-2026-11-25.md section 9).
- mLRS settings through mlsim.
- Untested: auto-rate against real attenuation; Redundancy under channel loss; first-gate-close overshoot on a
  real FC UART; preamble length never tuned.
