# MLINK on LR1121 / LR2021 (2.4 GHz): what only silicon can prove

Branch `mlink-lr-port`. The port builds; none of it has been on the air. Each item below says what to run, what
number to expect, and what to change if it comes out wrong. Run them in this order: 1 and 2 gate everything else.

## Builds

Same flags on every chip; the LR envs also need a 900 domain (the build script insists on one):

```
FLAGS="-DMLINK -DMLINK_FEI -DBENCH_STATS"                     # SX1280 (bench.tx_2400.superp-mav-tx / -rx)
FLAGS="-DMLINK -DMLINK_FEI -DBENCH_STATS -DRegulatory_Domain_FCC_915"   # LR1121 / LR2021
```

| chip | TX env + ELRS_UNIFIED_CONFIG | RX env + ELRS_UNIFIED_CONFIG |
|---|---|---|
| LR1121 | `Unified_ESP32_LR1121_TX_via_UART` + `generic.tx_dual.gemini` (or `radiomaster.tx_dual.nomad`) | `Unified_ESP32_LR1121_RX_via_UART` + `generic.rx_dual.true_diversity` (DBR4/XR4) |
| LR2021 | `Unified_ESP32S3_LR2021_TX_via_UART` + `bench.tx_dual.superp-lr2021-tx` | `Unified_ESP32S3_LR2021_RX_via_UART` + `bsip.rx_dual.dual-lr2021` |

Use `mavlink-lab/hw/build.sh`-style invocation with your own `PLATFORMIO_BUILD_DIR`. MAVLink link mode, as on SX1280.
`MLINK_PCR=0` (LI only) and `MLINK_PCR=1` (always plain) isolate the per-packet-CR questions.

## 1. 128-byte SPI transfers (SPIEx chunking with CS held)

What changed: `SPIEx::_transfer` now sends anything over 64 bytes in 64-byte pieces with `cs_keep_active` set, so CS
stays low across pieces. LR1121 `WriteBuffer8+SetTx` of a 128 B packet is 133 bytes on the wire; LR2021 FIFO
write is 130, FIFO read 130.

- Logic analyser on SCK/NSS/MOSI during a max-size MLINK uplink: expect **one** NSS-low window of 133 bytes (LR1121)
  or 130 (LR2021) with a ~1-3 us SCK gap every 64 bytes and **no NSS glitch** at the gaps, including the gap before
  the last piece (classic ESP32 releases `cs_keep_active` only after the last piece has started; S3/C3 latch it at
  `cmd.update`). If NSS blips, the radio sees two commands: TX goes out with a short/garbage payload.
- Functional: `MLINK_PCR=0`, M20, both ends LR. `#RXH len/8` histogram must reach the 120-128 bin with CRC fails
  (`#RXS` / bench CRC counters) at the clean-link level (<1 %). Short packets only = chunking broken.
- LR1121 only: the custom-firmware `WRITE_BUFFER8_SET_TX` combo (0x0704) has never been sent more than 35 bytes. If
  long packets fail while the SPI trace is clean, split it into WriteBuffer8 (0x0109) + SetTx in the driver.

## 2. Explicit header, variable length, rate switch on the LR drivers

What changed: Config() goes explicit/variable-length when PayloadLength > 13, `ReconfigLoRaMlink`, `TxLen` per packet,
RX length from GetRxBufferStatus + ReadBuffer8 + GetPacketStatus (LR1121) or GetRxPktLength 0x0212 (LR2021).

- Link up on M150 (rendezvous), then auto-climb: expect the same rungs as SX1280 at the same RSSI (M20 at short
  range). `#RXW appl` should count switches with `ign` 0.
- 30 forced switches (`hw/switch_stress.py`): expect 0 failed, as on SX1280.
- RSSI/SNR in link stats must look sane (-30..-110 dBm, SNR in dB x4 on LR): the LR1121 explicit path fills the
  stats from GetPacketStatus, not the GET_PACKET combo.
- Parameters are changed after `SetMode(FS)` before every TX and in FS after TX-done (restore). Neither datasheet
  says SetModulationParams/SetPacketParams are allowed in FS. If TX-done never comes or RX goes deaf after the
  first TX, move both to STDBY_XOSC (costs TX startup time; re-measure `MLINK_DL_LATENCY_US`).

## 3. LI receiver decodes plain explicit-header packets (gates per-packet CR)

SX1280 result: an LI 4/8 receiver decoded 3001 plain 4/6 packets with 13 CRC fails. Unknown on LR1121, LR2021.

- `MLINK_PCR=1` (always plain) on the sender, normal build (LI 4/8 configured) on the receiver, M60/M100/M150, clean
  link: expect `#RXP rxPlain` to climb at the uplink rate and CRC fails < 1 %. Run TX->RX and RX->TX.
- Fail (rxPlain ~0, CRC/header errors up): per-packet CR is not possible on that chip. Build with `MLINK_PCR=0` for
  it and keep the capability bit off (PLAN-900-DUALBAND section 4).
- LR2021 datasheet note (9.9.3): `invert_iq` "behaves differently" at the SX1280-compatible bandwidths (812/406/203).
  The stock 2.4 rates already live with that; it matters in 6 below.

## 4. Time on air vs the formula

`mlink_toa.h`: plain CR and preamble terms are the same on all three chips; the long-interleaver count follows
SWDR001 on LR11xx, and LR2021 is *assumed* to match (no lr20xx driver or datasheet formula). Expected
(us, preamble 12, explicit header, CRC off):

| rung | len | SX1280 cfg | LR1121 cfg | LR2021 cfg | plain 4/6 SX / LR1121 |
|---|---|---|---|---|---|
| M20 (4/7) | 17 / 64 / 128 | 2964 / 8202 / 15370 | 2966 / 8207 / 15379 | 2964 / 8202 / 15370 | 2688 / 2690, 13322 / 13330 at 128 |
| M60 (LI 4/8) | 17 / 64 / 128 | 11067 / 30917 / 57698 | 11389 / 31094 / 58049 | 11382 / 31074 / 58014 | 44780 / 44808 at 128 |
| M100 (LI 4/8) | 17 / 64 / 128 | 19929 / 53957 / 99958 | 19941 / 53990 / 100020 | 19929 / 53957 / 99958 | 77588 / 77635 at 128 |
| M150 (LI 4/8) | 17 / 64 / 128 | 36076 / 95311 / 175970 | 36729 / 96000 / 176709 | 36706 / 95941 / 176601 | 136271 / 136355 at 128 |

- Measure with `BENCH_STATS`: TX-side `benchToaUs[len]` (TXnb -> TX-done) minus the TX startup (measure it once
  with a 1-byte packet against the formula), for len 17/64/128 on each rung, `MLINK_PCR=0` and `=1`.
- Pass: within 1 symbol (M20 39 us, M60 158 us, M100 315 us, M150 630 us). SX1280's LI formula ran ~1.3 symbols short
  at SF8; if LR comes out short too, the 4-symbol end-of-frame guard covers it, but fix the formula.
- RX side: `MlinkPfdSlackUs` / PFD offset histogram should centre like on SX1280; a constant offset per rung means
  the formula is off by that much.

## 5. FEI

There is none: the LR20xx datasheet (rev 2.1) has no LoRa frequency error output, and SWDR001 exposes none for LR11xx.
`FrequencyErrorAvailable()` stays false, so the shared MLINK correction never moves (FreqCorrection = 0) on LR chips.

- Check that it is harmless: LR TX vs LR RX at M150 (narrowest margin: LoRa tolerates ~+-25 % of BW = +-100 kHz =
  +-42 ppm at 2.4 GHz, two TCXO/XO budgets). Note `#RXS`/FreqCorrection stays 0 and LQ matches a cold vs warm TX.
- If an XO board drifts out: LR2021 has an extended frequency-tolerance mode (register 0xF30A2C bits 17:16 = 1,
  +-33 % of BW, datasheet 9.7). Costs sensitivity; measure before enabling.

## 6. Cross-chip links (SX1280 <-> LR1121 / LR2021)

Same air format on paper (BW 812.5/406.25 kHz on SX1280 and LR2021, Semtech lists 812/406 kHz for LR1121; SF, CR,
sync word, preamble, IQ as configured).

- SX1280 TX + LR1121 RX, then reversed; same for LR2021. Expect link-up on M150 and the same rung choice as a
  same-chip pair at the same attenuation; per-packet CR only where item 3 passed on the *receiving* chip.
- LR1121 BW is 0.06 % off SX1280's 812.5/406.25 kHz if Semtech's numbers are exact: over a 128 B M150 packet that
  is ~100 us of drift, inside the PFD window. A consistent ~100 us PFD offset on cross-chip only is that, not a bug.
- If no link at all: check IQ (see item 3 note) and the LoRa sync word first.

## 7. Multi-radio speed mode (KeepOtherRadioIrq)

LR drivers read-and-clear the IRQ in GetIrqStatus, so with `KeepOtherRadioIrq` set, `CheckForSecondPacket()` does
not touch the other radio at all (its own DIO ISR picks up packet B). Diversity RSSI for packet A is then only from
the radio that got it.

- Dual-radio LR TX and RX, multi-radio Speed: `#MR rxB` / `txB` must climb at the same rate as A packets, and the
  FTP M20 time should be about half of Off (SX1280: 60.3 s off, ~30 s speed).
- Redundancy mode: `hasSecondRadioGotData` must still be set on duplicates (RSSI2 updates in link stats).
