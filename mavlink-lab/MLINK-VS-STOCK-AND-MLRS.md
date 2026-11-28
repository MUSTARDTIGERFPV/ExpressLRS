# MLINK vs stock ELRS MAVLink vs mLRS

tl;dr: MLINK is a dedicated MAVLink link mode for ELRS 5.x. It parses MAVLink, retransmits what has to arrive, drops stale telemetry that doesn't, and picks its own rate and coding rate as the link changes. On 2.4 GHz it moves ~35 kbit/s of FTP on one radio and ~65-70 kbit/s with two, and keeps a link at RSSIs where mLRS has stopped. All numbers here are SX1280 bench or model results unless marked otherwise. 900 MHz is still paper (see `PLAN-900-DUALBAND.md`).

## At a glance

| | stock ELRS MAVLink | mLRS | MLINK |
|---|---|---|---|
| What goes over the air | raw UART bytes in <=62 B chunks | raw bytes (optional mavlinkX compression, 19 Hz only) | MAVLink parsed into compact records, rebuilt on the far end |
| Retransmission | StubbornSender: 1 chunk in flight, 1-bit ack | 1-bit stop-and-wait, 1-2 retries then gives up | selective repeat, 16 segments in flight, cumulative ack + 16-bit SACK |
| Telemetry under load | queues behind everything else | queues behind everything else | latest-wins per stream, delta coded against an acked copy |
| Rate | user picks one | user picks one | automatic, 4 rungs |
| Coding rate | fixed per rate | fixed LI 4/5 | per packet: plain 4/6 or LI 4/8 |
| Packet length | fixed | fixed 91 B | variable, explicit header, up to 128 B |
| Uplink/downlink split | fixed telemetry ratio (forced 1:2) | fixed | granted per frame by the TX |
| Two radios | Gemini diversity | diversity | Off / Redundancy / Speed (~2x) |

## Stock ELRS MAVLink, briefly

Stock MAVLink mode is a byte pipe bolted onto the RC link. The TX forces telemetry to 1:2, cuts UART bytes into CRSF-sized chunks, and sends them through StubbornSender, which keeps one chunk in flight and waits for a 1-bit confirm before sending the next. Full-res modes carry 10 B per packet, std modes 5 B. The ceiling works out to roughly rate/2 x 10 B down, so 200 Hz Full on 900 is ~1000 B/s down and ~500 B/s up, before any loss.

The "it drops out" reports come from the RX side: the 1 KB FIFO fills, the UART driver drops bytes mid-frame, and the FC sees broken MAVLink. RADIO_STATUS reports raw buffer fill every 10 ms, which ArduPilot doesn't handle gracefully during param bursts.

## mLRS, briefly

mLRS is a much better MAVLink radio than stock ELRS and the thing to beat. On SX1280 it uses LI 4/5, implicit header, LoRa CRC off with its own CRC16, and fixed 91 B frames (TX: 18 B RC + 64 B serial, RX: 82 B serial). Modes:

| mode | modulation | cycle | sensitivity |
|---|---|---|---|
| 50 Hz | SF5 / 812 kHz | 20 ms | ~-105 dBm |
| 31 Hz | SF6 | 32 ms | ~-108 dBm |
| 19 Hz | SF7 | 53 ms | ~-112 dBm |
| FLRC 111 Hz | FLRC | 9 ms | ~-104 dBm |

Its ARQ is 1-bit stop-and-wait with one or two retries, after which the frame is dropped and the parser resets, so it is not actually reliable. mavlinkX compression rewrites headers and squeezes bytes; the author measured ~15 % overall and only enables it at 19 Hz. Flow control ("method C") synthesizes RADIO_STATUS from measured link-out rate against capacity, aiming at 75-85 %. That part is good, and we do something similar.

The user picks the mode. If the link goes past that mode's sensitivity, it drops.

## MLINK frame

The TX is master. Each frame is one uplink then one downlink, and the link hops every frame. The uplink carries the downlink *grant* for the same frame: how many bytes the RX may send back. So the up/down split changes every frame with no shared state to lose, and the RX only ever transmits in response to an uplink it decoded.

The 2.4 GHz ladder:

| rung | modulation | coding | frame | sensitivity |
|---|---|---|---|---|
| M20 | SF5 / 812 kHz | fixed 4/7 | 20 ms | -107 dBm |
| M60 | SF6 / 406 kHz | per packet, LI 4/8 base | 60 ms | -112 dBm |
| M100 | SF7 / 406 kHz | per packet, LI 4/8 base | 100 ms | -114 dBm |
| M150 | SF8 / 406 kHz | per packet, LI 4/8 base | 150 ms | -117 dBm |

Packets are explicit header and variable length, up to 128 B. A short packet costs short airtime, and the RX times its PFD from the actual ToA of what it received.

## Data plane

MAVLink is parsed on the way in and sent as records: a 1 B message table index, a 1 B sys/comp pair index, a length, and the payload. The far end rebuilds a MAVLink v2 frame with its own sequence number and a fresh CRC. Header overhead alone drops to ~0.73x of raw in the SITL traffic study.

Every message is classified from a generated table (301 messages from pymavlink ardupilotmega):

* **Streams** (ATTITUDE, GPS_RAW_INT, SYS_STATUS, ...) go in a latest-wins table keyed by sys/comp/msgid/instance. A newer copy replaces a queued older one, so a slow link lowers update rates rather than queuing stale attitude behind a param download. Streams are delta coded: XOR against a previous version the receiver confirmed it holds, then zero-run-length encoded. The receiver keeps 4 versions per slot, and a lost base triggers a reset to full copies. In the traffic study this got streams to ~0.3x of raw.
* **Reliable** traffic (commands, missions, params, FTP, STATUSTEXT) goes on an ordered byte stream with selective-repeat ARQ: 16 segments in flight, cumulative ack plus a 16-bit SACK bitmap, so one lost packet costs one resend and not a stall. There are two lanes: a 4 KB priority lane for commands, missions and STATUSTEXT, and a ~60 KB bulk lane sized for a full ArduPilot param list. A COMMAND_LONG never waits behind a param burst.
* **ELRS's own CRSF** (RX Lua, device info) rides the reliable lane as a record type, so Lua works over MLINK.

Flow control is a gate on the bulk lane, reported to the FC as RADIO_STATUS. It is checked on every call and keeps 24 KB of headroom above the close point; that fix took FTP bursts at 460800 from losing most of every burst to losing almost nothing. The RX UART gets a 4 KB ring and a 32 B FIFO threshold, which took dropped frames at 460800 from ~127 to 0 per run.

## Per-packet coding rate

A fixed CR can't win. On a clean link LI 4/8 costs 20-40 % of throughput against 4/6, and against a co-located burst source plain 4/6 dies at ~3 symbols while LI 4/8 survived 24-symbol bursts on the bench.

The trick that makes per-packet CR possible: an SX1280 configured for LI 4/8 decodes an explicit-header plain 4/6 packet (3001 OK / 13 CRC fail on the bench). The other direction mostly fails. So both receivers always sit in LI 4/8, and each sender picks plain or LI per packet. Plain packets carry a flag bit so the receiver uses the right ToA, and the radio swaps CR for one TX in the TX-done ISR.

The policy is a goodput rule. Each end tracks the loss of its own plain and LI packets from the peer's got-your-last bit, and sends plain while `(1 - Lp) x r > (1 - Ll)`, where r ~1.3 is plain's bytes per airtime advantage. While in LI it probes 8 plain packets every 1 s, backing off to 32 s while the probes keep failing.

M100, 3-symbol bursts, decoded kbit/s (uplink / downlink):

| burst duty | LI only | plain only | adaptive |
|---|---|---|---|
| 0 % | 7.8 / 7.0 | 10.1 / 9.7 | 10.1 / 10.2 |
| 35 % | 7.8 / 7.0 | 6.6 / 6.5 | 7.7 / 7.8 |
| 100 % | 7.8 / 6.9 | 0 / 0 (link lost) | 7.5 / 7.2 |

Adaptive matches or beats the better fixed mode in both directions, and costs at most ~5 % against LI-only under heavy bursts (the probes).

## Rate changes, and why they're safe

The TX runs auto-rate. Margin is `min(uplink RSSI, downlink RSSI) - sensitivity of the current rung`. RSSI doesn't depend on the rate, so the same number predicts the margin a faster rung would have; SNR wouldn't, since it scales with bandwidth.

* Step down when margin < 0 dB or LQ < 50.
* Step up when the faster rung would still have 4 dB of margin, LQ >= 70, and that held for 20 evaluations.
* Hold 1 s after any switch.
* Right after connecting, an early phase judges on frames since connect (8 frames over >= 1 s on slow rungs) and jumps straight to the fastest rung with margin, rather than climbing one rung at a time.

A switch is announced as "rate r from the frame whose nonce is n" in a control chunk in every uplink for 5 frames, then both ends switch on frame n. There's no ack, and none is needed, for three reasons:

1. **Both ends have every rung prepared.** ToA and grant tables for all rungs are built ahead of time, and switching is an ISR-safe table select. Nothing is computed at the switch.
2. **In-flight data survives.** ARQ segments are sized to the smallest maximum across all prepared rungs, so a segment queued at M20 still fits at M150. A switch never strands a half-sent segment.
3. **A missed switch has a known recovery.** If the RX misses all 5 announcements (at LQ 50 that's 1 in 32), the link drops, and both ends fall back to the rendezvous below.

On the bench: 30 forced switches per configuration, 0 failed, a few recovered through rendezvous. Injected-loss stepping 0/20/40/60/0 % moved the rung in the right direction with no flapping and no link loss. That test doesn't prove the rung choice at real range, since injected loss doesn't depend on the rate.

Three stock behaviors broke this and are fixed for MLINK: `lock_on_first_connection` froze the RX on its first rate, so one missed switch meant no link until reboot; the RX scan dwell went to 10x after any packet (132 s at M150); and a pinned rate made the TX wait on that rate after a loss.

## Rendezvous

There's no searching in MLINK. After the last packet both ends stay on their current rung for 4 s (`MLINK_GRACE_MS`), which rides through fades and shadowed turns without a resync. After that, both go to the slowest rung, M150 (-117 dBm), and meet there.

* A MAVLink RX parks on M150 and listens, including at boot. It never scans.
* The TX enters M150 one hop before the sync channel, so its first frame is a SYNC, and re-arms that every 6 s while nobody answers.
* SYNCs always name the rung actually on the air, not the configured one.
* Once linked, the early phase of auto-rate jumps to the fastest rung with margin.

Measured, 3 reps each:

| event | connected | on M20 |
|---|---|---|
| cold start | 9.9-11 s | 13.9 s |
| RX reboot | 8.0-8.2 s | 12.0-12.2 s |
| 2 s fade | never left M20 | |
| 15 s fade | 4 s after it ends | |

A 2 h soak (387 random cold starts, reboots and 1-20 s fades) had 0 failures; a later 45 min run with the faster early phase was also clean and cut time-to-M20 by ~2 s. Cold start to a full 1369-parameter list in the GCS is ~21 s.

The RX lock code needed a pile of fixes to work at 150 ms frames that stock's fast rates hide: a lock timeout shorter than the sync channel's revisit, a connect test that passed on 3 packets, PFD filters that took 15 s to forget their initial error, and an unsigned compare between loop and ISR timestamps that made a fresh packet look 49 days old.

## Corrections and fixes stock never needed

* **Frequency correction.** MLINK uses explicit header, so FEI is on. Radio 2's FEI was updating its correction while it was tuned with radio 1's, with no feedback, and it random-walked to ~-200 kHz. Both radios share one reference, so MLINK uses one correction for both.
* **Downlink radio choice.** In Gemini, the RX swaps which radio holds which frequency every hop, and MLINK hops every frame. After a missed uplink, the downlink went out on a radio now on the wrong frequency, so a missed uplink lost its downlink 97-100 % of the time. The RX now sends on whichever radio holds the frequency role that last received. Stock telemetry probably has the same pattern when a hop falls between the last uplink and a telemetry slot.
* **Guard time.** Measured SF8 LI uplinks run ~0.8 ms longer than the formula, which pushed max-length downlinks into the next uplink. The end-of-frame guard is now max(1.5 ms, 4 symbols).

## Two radios

Chosen on the TX, announced in every uplink, followed by the RX from its next hop. One radio at each end always stays on the primary frequency, so a mode change or mismatch never cuts the link.

* **Off:** one frequency, both radios receive.
* **Redundancy:** Gemini both ways, downlink on both radios.
* **Speed:** packet A on the primary frequency, packet B on the gemini frequency, same slot. B carries only reliable data and acks, so losing B never confirms a delta base the peer doesn't have.

M20 MAVLink FTP, 256 KiB file, byte-compared: 34.7 kbit/s Off and Redundancy, 64-71 kbit/s Speed. Theory says ~44 / ~87, so we're at ~78 % of it; the rest is overshoot at the first gate close and the hole-fill tail. Params: 8.5 s Off, 4.3 s Speed at M20. Redundancy's value is surviving channel loss, which hasn't been tested with a real interferer.

## Goodput vs RSSI (modeled)

From `climb/mlrs_compare.py` (AWGN) and `climb/mlrs_compare_noisy.py` (Rician K = 6 dB plus 3 ms bursts at 10/s). Downlink kbit/s.

| | strong signal | at -90 dBm, noisy | lowest usable RSSI |
|---|---|---|---|
| MLINK | 41.8 | 33.1 | ~-120 dBm |
| MLINK Speed | 83.6 | 66.2 | ~-120 dBm |
| mLRS FLRC | 72.9 | 65.2 | ~-106 dBm |

The model agrees with the bench at M20 within ~8 % (37.6 modeled vs 34.7 measured). In the noisy model mLRS is gone by -110 dBm; MLINK still moves ~1.9 kbit/s at -115. mLRS FLRC is faster than single-radio MLINK on a strong link, and Speed mode is faster than both.

## What isn't proven yet

* Auto-rate against real attenuation, not injected loss.
* Redundancy under real channel loss.
* Mixed-CR decode on LR1121 / LR2021; everything above is SX1280.
* Gate-close overshoot on a real FC UART (the bench number may be SITL socket buffering).
* Dynamic power and auto-rate fighting each other; the rule (power up before rate down, rate up before power down) isn't built.
* Preamble length was never tuned.
* ArduPilot 4.7.3's FTP wedges if a GCS disconnects mid-burst. That's an ArduPilot bug, but it shows up as a link problem.
