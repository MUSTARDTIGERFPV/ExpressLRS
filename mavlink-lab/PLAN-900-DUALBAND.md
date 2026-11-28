# MLINK on 900 MHz and dual-band: plan

Status: design plan, 2026-11-27. Nothing here is built. Every number marked *modeled* comes from the Semtech airtime formula
plus ELRS's own RFperf sensitivities (`src/src/common.cpp`); the 900 rungs have not been on the air. Scripts:
`mavlink-lab/climb/subghz_ladder.py` (airtime) and `climb/ladder3.py` (rung sizing).

## tl;dr

* **Yes, it can be dynamic.** Each end advertises a capability word at link-up, and both build the same ladder from a
  fixed rung catalog filtered by what *both* radios can do. The user sets Link Mode = MAVLink and (on dual-radio
  hardware) Multi-Radio. No chip-specific settings, no rate picker. An LR chip climbs to SF5 / BW1000 / long-interleave
  rungs when its peer can too, and quietly uses the shared subset when its peer is an SX127x.
* **900 ladder:** S40 / S60 / S120 / S200 for everyone LR, S20 on top for LR2021 pairs, S360 at the bottom as a range
  rung. SX127x pairs get S120 / S200 / S360 (+ an optional implicit-header S60i).
* **On dual-band hardware the 2.4 GHz ladder mostly collapses to M20.** 915 MHz has ~8.5 dB less free-space path loss,
  so S40 (-111 dBm) behaves like a -119.5 dBm 2.4 GHz rung while carrying more than M60. Auto-rate runs one
  combined ladder: M20 -> S40 -> S60 -> S120 -> S200 -> S360.
* **Dual radio + dual band:** one two-lane engine with a duplication policy. Redundancy = priority traffic on both lanes,
  bulk on whichever is faster. Speed = bulk split by measured lane capacity, *control/RC/acks still on both lanes*, so
  losing a band costs capacity, never the link. Timing on a shared 10 ms tick grid so each band runs its own rung.
* **SX127x:** keep it at the protocol level (it is only capability bits and a few catalog rows). Ship SX127x TX
  modules (ESP32) with the 900 work. SX127x *receivers* are mostly ESP8285, and MLINK's ~53 KB endpoint does not fit
  there today; that is a separate RAM project, gated on measuring the ESP8285 heap.

## 1. What the silicon can do

From the drivers in this tree (`LR1121_Regs.h`, `LR2021_Regs.h`, `SX127xRegs.h`) and the bench notes:

| | SX127x | LR1121 | LR2021 | SX1280 |
|---|---|---|---|---|
| Bands | 900 (433) | 900 + 2.4, one at a time | 900 + 2.4 | 2.4 |
| Sub-GHz LoRa BW | 125/250/500 | up to 500 | 500 in driver, 1000 per datasheet (enum not in driver yet) | - |
| 2.4 LoRa BW | - | 203/406/812 | 812 in driver (406 = 0x0E per bench notes) | 203/406/812/1625 |
| Lowest SF | SF6, *implicit header only* | SF5 | SF5 | SF5 |
| Long interleave | no | LI 4/5, 4/6, 4/8 | LI 4/5, 4/6, 4/8 | LI 4/5, 4/6, 4/8 |
| Mixed-CR decode (rx parked in LI, decodes plain) | n/a; explicit header carries CR, so plain 4/6 vs 4/8 per packet works | **unverified** | **unverified** | verified (3001/13) |
| FLRC | no | no | yes (2.4) | yes |
| ESP32 64 B SPI shot | HAL not chunked yet | HAL not chunked yet | HAL not chunked yet | fixed |

ELRS already runs SX127x <-> LR1121 interop on SF6-SF9 / BW500 (LR1121 rows 3-8 mirror the SX127x table), so that
shared subset is proven on the air for ELRS packets.

## 2. The rung catalog

One global table, compiled identically into every 5.x build, indexed by a stable catalog ID (OTA 5 is already a break,
so the ID space is free). Each row: band, modulation, frame length, max payload, sizing CR, capability requirements,
sensitivity. Today's M20/M60/M100/M150 become rows 0-3 unchanged.

### 900 MHz rungs (*modeled*)

The frame is uplink (40 B) + downlink + 2 turnarounds + guard (max(1.5 ms, 4 symbols)), rounded up to the 10 ms grid
(section 5). Fast rungs are sized for plain 4/6 at 128 B; slow rungs for LI/plain 4/8 at 128 B, so plain 4/6 packets
carry more in the same airtime (the plainFit trick we already use on 2.4).

| Rung | Modulation | Frame | Downlink, 4/6 | Downlink, 4/8 | Sens. | RC rate | Needs |
|---|---|---|---|---|---|---|---|
| S20 | SF5 / BW1000 | 20 ms | 155 B, 57.6 kbit/s | 115 B, 41.6 | ~-108 (est.) | 50 Hz | LR2021 both ends, FCC915 only |
| S40 | SF5 / BW500 | 40 ms | 177 B, 33.2 | 132 B, 24.2 | -111 | 25 Hz | LR both ends |
| S60 | SF6 / BW500 explicit | 60 ms | 156 B, 19.3 | 117 B, 14.1 | -112 | 17 Hz | LR both ends |
| S60i | SF6 / BW500 implicit, fixed 4/6, fixed length | 60 ms | 128 B fixed, ~15.6 | - | -112 | 17 Hz | any SX127x end (optional) |
| S120 | SF7 / BW500 | 120 ms | 185 B, 11.6 | 136 B, 8.3 | -117 | 8.3 Hz | all |
| S200 | SF8 / BW500 | 200 ms | 172 B, 6.4 | 128 B, 4.7 | -120 | 5 Hz | all |
| S360 | SF9 / BW500 | 360 ms | 172 B, 3.6 | 131 B, 2.7 | -123 | 2.8 Hz | all |

Notes:
* Sensitivities are the existing ELRS RFperf figures for the same SF/BW (LR1121 rows); S20 is S40 minus 3 dB for the
  doubled bandwidth. Like the 2.4 rungs, the real 50% points will need measuring; the model put 2.4 rungs 1-3 dB
  optimistic against the table.
* Every frame is under 400 ms, so a hop per frame satisfies the 400 ms dwell rule everywhere.
* The rendezvous rung is **S200**, not S360: acquisition is bounded by one sync-channel visit per pass over the hop
  table, 40 hops x 200 ms = 8 s on FCC915 (12 s at S360 would be worse than M150's 12 s). S360 is only reached by
  stepping down from S200.
* Max payload rises from 128 to ~185 B. That costs a few hundred bytes of buffers, and `segMax` must come from the
  *negotiated* ladder, not every compiled rung (today it is the min over all rates, which already cost us on 2.4).
* RC at 2.8-5 Hz on S200/S360 is fine for a GCS link; failsafe still runs off the 4 s grace, not packet rate.

### SX127x specifics

* SF7+ is explicit header, so the receiver reads the CR from the header: per-packet CR works as **plain 4/6 vs plain
  4/8** (no LI on SX127x). Burst tolerance is ~2 symbols at 4/8, but at 256 us+ symbols that is 0.5-1 ms, which matters
  less at 900 than at 2.4 (no co-located 2.4 sources).
* SF6 is implicit-header only: fixed length both ways, fixed CR, no per-packet CR flag in the PHY header (the
  bit in byte 0 still works but the CR itself cannot change). That is why S60i is a separate row. It buys ~8 kbit/s
  over S120 at -112..-117. **I'd build it last and keep it only if the bench says it's worth it.**

## 3. Ladders by pairing

Auto-rate runs on the intersection, sorted by sensitivity.

| Pair | 900 ladder | Peak goodput (down, modeled) | Reach |
|---|---|---|---|
| LR2021 <-> LR2021 (FCC915) | S20, S40, S60, S120, S200, S360 | ~55 kbit/s | -123 |
| LR <-> LR (any mix of LR1121/LR2021) | S40, S60, S120, S200, S360 | ~33 | -123 |
| any <-> SX127x | (S60i), S120, S200, S360 | ~12 (S60i ~16) | -123 |

**If we drop SX127x:** the LR rows are the whole design. Every rung has LI, so one CR policy (plain 4/6 vs LI 4/8,
already written) covers both bands, no implicit-header path, no plain/plain policy variant.

**If we keep SX127x:** the extra work is small and contained: the capability bit, the plain/plain CR policy variant
(same goodput rule, different CR pair), the SX127x HAL's 64 B SPI chunking and explicit-header max-length handling,
and optionally S60i. My recommendation is to keep it, since the negotiation makes it nearly free, but treat ESP8285
receivers as out of scope until section 7 is answered.

## 4. Dynamic capability negotiation

The goal: no setting decides whether something works. Each side says what it is; both compute the same ladder.

**Capability word** (16 bits per radio, up to 2 radios):
* band bits: 900, 2.4
* sub-GHz max BW (500 / 1000), min SF (5 / 6), SF6 explicit ok, LI ok, mixed-CR decode ok
* max payload class (128 / 255)
* radio count and whether the two radios can be on different bands at once

The regulatory domain is not negotiated: a domain mismatch already cannot link (different hop tables), and the
domain feeds the catalog filter locally (S20 only on FCC915, EU868 caveats below).

**Exchange:**
1. Both sides rendezvous on the slowest common *base* rung for a band they share. That is S200 if both can do 900,
   else M150. Base rungs never need negotiation, so they are decodable by every chip in that band.
2. The TX puts its caps in the SYNC packet (room exists: SYNC is padded to max length in explicit-header mode).
3. The RX answers with its caps in a new CTRL record in its first downlinks, next to the session byte. The session
   handshake (`MLINK_CHUNK_SESS`) already resets lanes on a peer reboot, and we fold a caps hash into it, so
   swapping hardware renegotiates instead of misbehaving.
4. Both sides compute `ladder = catalog ∩ capsTX ∩ capsRX ∩ domain`, deterministically. The TX's existing rate switch
   ('R' rate nonce in CTRL) now carries the catalog ID, not a per-chip table index. If the RX gets a switch to a rung it
   can't do (bug or stale caps), it ignores it, the switch times out, and the TX drops that rung and re-advertises.
   That's the same revert path a missed switch uses today.

**Auto-rate across bands:** `mlinkAutoRate` already works on margin against the rung's sensitivity plus LQ. Across
bands a single radio can't measure the other band, so it predicts:
`margin_900 = margin_24 + offset` (offset starts at 8.5 dB free space and is learned every time both bands have been
seen recently). A wrong prediction just costs a failed switch and a revert, which we already handle. With one radio
per band, both margins are measured directly and there is no guessing.

**What the user sees:** Link Mode: MAVLink. Multi-Radio: Off / Redundancy / Speed on dual-radio hardware. On dual-band
hardware, one more selector, **Band: Auto / 2.4 only / 900 only**, because antennas and regulatory situations are
real reasons to force one. Lua shows the current rung and band read-only.

## 5. Dual radio x dual band

### Hardware topologies

| TX \ RX | single-band 1 radio | single LR (dual-band capable) | 2 radios, same band | 2 radios, one per band (or 2x LR) |
|---|---|---|---|---|
| Effective modes | Off only | Off, single radio crosses bands | Off / Redundancy / Speed (today's gemini) | Off / Redundancy / Speed, cross-band or same-band |

The effective mode is the minimum both ends can do (from the caps word). A dual-radio TX facing a single-radio RX
runs Off. A second TX radio can't help a receiver that only listens on one frequency.

### One two-lane engine, two policies

Today Speed sends packet A on the primary frequency and B on the gemini frequency in the same frame, with B carrying
reliable data only. Cross-band breaks the "same frame" part, because the two bands run different rungs with different
frame lengths. So generalize: **two lanes, each with its own rung and frame clock, one shared scheduler.**

* **Lane = (radio, band, rung).** The reliable lane (SR-ARQ), latest-wins streams, RC and CTRL records are already
  lane-agnostic records; the scheduler decides which lane carries what.
* **Redundancy policy:** RC, CTRL, acks, commands and latest-wins telemetry go on *both* lanes. Bulk (params, FTP,
  mission) goes on the lane with the higher measured goodput, and retransmissions go to the other lane when the
  first loses a segment twice. Receivers already dedupe (SR-ARQ sequence numbers; latest-wins by version; newest RC
  wins).
* **Speed policy:** the same priority set still goes on both lanes. That's small: ~20-30 B per frame. Bulk splits in
  proportion to each lane's measured goodput. This is a change from today's Speed, and it means a dying band costs its
  share of capacity, never the link.
* **Same-band gemini** (both radios on 2.4, or both on 900) keeps today's lockstep behavior as a special case: both
  lanes on the same rung, same frame clock.

### Timing: a 10 ms tick grid

One hardware timer per side, ticking every 10 ms. Every rung's frame is a whole number of ticks (M20 = 2, M60 = 6,
M100 = 10, M150 = 15, S20 = 2, S40 = 4, S60 = 6, S120 = 12, S200 = 20, S360 = 36), and frames start on tick
boundaries. Each lane keeps its own tick counter and its own tock (downlink) offset. That keeps one PFD and one timer:
* The RX PFD locks to uplink arrivals on whichever lane has better LQ (it switches with hysteresis), since both lanes'
  frames start on the same grid.
* Per-lane tocks: the current design uses the timer for the tock. With two lanes the second lane's tock needs a
  one-shot (esp_timer). **That's the main timing risk.** esp_timer was ms-late in the burst bench before (we forced
  burst-off at TX done for that reason). Fallback: schedule the second lane's downlink from its own RX-done ISR plus a
  fixed delay, which doesn't depend on a timer at all.
* Hops: both lanes advance their own hop pointer per own frame on their band's table. `FHSSusePrimaryFreqBand` /
  the DualBand sequence in FHSS already give separate tables per band.

### Which band each radio uses (dual-radio, dual-band hardware, Band = Auto)

The TX picks among {2.4+2.4, 2.4+900, 900+900} by predicted total goodput from measured margins, with hysteresis:
* Short range, big 2.4 margin: 2.4+2.4 gives ~80 kbit/s (two M20 lanes), more than 2.4+900 (M20 + S40 = ~73, or
  ~97 with S20 on LR2021).
* Default and middle distances: **2.4+900**. That's band diversity, and it keeps a measured margin on both bands, so
  the predictions above stop being predictions.
* 2.4 lane dead for N seconds: 900+900 gemini.

Redundancy prefers 2.4+900 always: band diversity is the point of the mode.

### Single LR radio crossing bands

The combined ladder M20 -> S40 -> S60 -> S120 -> S200 -> S360 (2.4 slow rungs are dominated by 900 rungs once you
account for path loss; they stay in the catalog for Band = 2.4 only). A cross-band switch is a normal 'R' switch plus
a band change at frame start. **Unknown: the LR1121 band-switch time** (PLL + image calibration). Measure it before
committing; if it's more than ~1 ms it needs a dedicated guard on cross-band switches only.

## 6. Regulatory (needs a real read before shipping, not just this note)

* **FCC915:** 40 channels at BW500 is what ELRS ships today. S20 (BW1000): 25 channels of ~1 MHz don't obviously fit
  in 902-928 under the FHSS rules, so it may have to go under the digital-modulation rules instead (6 dB BW >= 500 kHz,
  PSD limit). I'm not certain how either reading applies to ELRS today. **S20 stays off until someone checks.**
* **AU915:** 20 channels, same rungs.
* **EU868:** 863-870 is duty-cycle limited, and bulk MAVLink at our duty cycle very likely breaks it. Proposal: 900
  rungs disabled in EU868 unless the limits are confirmed to allow it, and dual-band hardware in the EU uses 2.4
  (CE_LBT). Note that MLINK frame mode with LBT on 2.4 hasn't been looked at either.
* **IN866:** 4 channels. Same duty question; disabled by default.

## 7. RAM and MCU budget

* MLINK today: ~53 KB endpoint heap + a bulk lane of up to 60 KB on ESP32, +13 KB static. Treat as the hard budget.
* New for this plan: catalog (~20 rows x ~16 B), second-lane rung state, per-lane timing, caps. All under 1 KB.
  Raising max payload 128 -> 192 adds a few hundred bytes of buffers.
* **ESP8285 (most SX127x receivers):** the endpoint doesn't fit as configured. Measure free heap on a stock 900 RX
  first. If there's ~30 KB, an "MLINK lite" profile (smaller reorder windows, fewer streams, a 4-8 KB bulk lane)
  might fit at reduced throughput. If not, MLINK on ESP8285 is off and those RXs stay on stock MAVLink mode. Check
  the host MCU of the LR1121 receivers too (ESP32-C3 has room).

## 8. Code changes

* `common.cpp` / `common.h`: catalog table replaces the MLINK rows; per-chip `isSupportedRFRate` becomes a caps check.
* `mlink_elrs.cpp`: ToA and `MlinkPrepareRate` generalized per chip family (SX126x/LR formula for SF5/6, SX127x
  low-data-rate optimize off at BW500 up to SF10), TxCr per driver, segMax from the negotiated ladder, caps CTRL
  record, lane scheduler policies.
* `tx_main.cpp`: `mlinkAutoRate` over the catalog ladder, cross-band offset learning, band-plan selection for dual radio.
* `rx_main.cpp`: 10 ms tick grid, per-lane frames and tocks, PFD lane selection.
* Drivers: `ReconfigLoRaMlink` + one-shot TX CR for LR1121, LR2021 and SX127x; 64 B SPI chunking in all three HALs;
  LR2021 BW1000 enum.
* FHSS: per-lane hop pointers (today one shared pointer with the dual-band table).
* Lua: Band selector on dual-band hardware; read-only rung/band display.

## 9. Order of work and what proves each step

1. **Catalog + caps negotiation, 2.4 only.** No behavior change on today's hardware. Proof: AX12 (SX1280) <-> SuperD
   still links and auto-rates; a forced-mismatch build refuses a rung it doesn't have and reverts cleanly.
2. **LR1121 on 2.4.** Port ReconfigLoRaMlink/TxCr/SPI chunking. Bench mixed-CR decode on LR1121 (the burst rig
   recipe) before relying on per-packet CR there.
3. **900, LR <-> LR, single radio.** S40-S360. Bench each rung's 50% point with the Riden-attenuator setup and compare
   to the table; run ota_ladder.sh + params/FTP like the 2.4 ladder.
4. **SX127x TX <-> LR RX**, then SX127x pairs (plain/plain CR policy). S60i last, only if step 3's numbers say the gap
   matters.
5. **Single LR radio crossing bands.** Measure band-switch time first.
6. **Two-lane engine:** tick grid, per-lane frames, Redundancy/Speed policies. Same-band gemini must still match
   today's Speed numbers (M20: 64-71 kbit/s FTP) before cross-band goes in.
7. **Cross-band dual radio** + band-plan selection. Soak with one band shadowed or attenuated mid-transfer: the link
   must stay up and FTP must continue at the remaining lane's rate.
8. ESP8285 RAM measurement and the lite-profile decision (can run any time; it gates nothing above).

## 10. Decisions for you

* Keep SX127x (recommended, via caps) or drop it?
* S20 / BW1000: chase the regulatory question now or park it?
* EU868/IN866: 900 disabled for MLINK by default, OK?
* Speed policy change (priority traffic duplicated on both lanes, ~20-30 B/frame): OK to apply to same-band Speed too?
  It costs ~10-15% of B's capacity on M20 and buys "a lane dying never drops the link".
* The rung names (S20/S40/...): fine, or do you want them to read differently in Lua?
