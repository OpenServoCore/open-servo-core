# OSC Dev CH32 - Changelog

Hardware revisions of the OSC Dev CH32 (`osc-dev-v006`) board. Newest first.

To get files at a specific revision, check out the corresponding tag (e.g. `git checkout osc-dev-v006-rev-a`) or browse the merge commit linked below.

---

## Rev 3A - 2026-11-24

**Goal:** Cost reduction for JLCPCB fabrication and assembly.

**Status:** Not validated yet. The first boards are on order from JLCPCB, and none has been built or powered up. The layout is on 4 layers (front, GND, `+3V3` plane with a `VSYS` region, back; JLCPCB's default stackup JLC04161H-7628, FR4 TG135) and follows JLCPCB's standard service with plugged vias. Same circuit as Rev. 2B on standard parts, so it can be assembled from the JLCPCB basic library plus a few extended lines. Firmware needs its own board constants for this revision, because boards built as Rev. 2A keep the old values.

### Removed

- The `VSYS` lamp, Dl1 and Rl1 on Rev. 2B. It said nothing the `3V3` lamp does not already say.

### Changed

- **References renumbered by sheet.** Power is 1xx, the MCU 2xx, the motor driver 3xx, sensing 4xx, the bus 5xx and the holes 6xx. The old letter names (`Rv1`, `Cp4`) put one value under several prefixes, and JLCPCB's BOM page flagged every such line. The README has the table from old names to new, and this section uses the new names. The overview sheet is now the last page, so KiCad's sheet numbers match the hundreds.
- **Connector values name the part**, so identical connectors group as one BOM line. The function name (LINKE, NTC, TTL and so on) moved to a `Function` field that the schematic still shows.
- **LDO** HT7533-1 (SOT-89, +/-3 %) -> SPX3819M5-L-3-3 (SOT-23-5, +/-1 %, 57 ppm/C typical, thermal shutdown). `+3V3` is the ADC reference, so every absolute volt and amp rides on this part. EN is tied to `VSYS`. Input range drops from 30 V to 16 V (20 V absolute max), still above the 11 V the DRV8212P allows on `VSYS`.
- **MCU** CH32V006F8P6 (TSSOP-20) -> CH32V006F8U7 (QFN-20, 3 x 3 mm, 0.4 mm pitch). Same chip in the package the swap board uses, and JLCPCB had none of the TSSOP part. Every QFN pin number is the TSSOP number minus 3, and the exposed pad is a second `VSS` with four open vias to the ground plane. The pin pads are 0.2 x 0.665 mm, the land JLCPCB uses for this part, so they stay clear of the chip's ground pad.
- **Four ADC inputs swapped pins** so the QFN could be routed. `VSNA` moves from `PD5` (`A5`) to `PA2` (`A0`), `VSNB` from `PD6` (`A6`) to `PA1` (`A1`), `VPOS1` from `PA1` (`A1`) to `PD5` (`A5`), and `VPOS2_NTC` from `PA2` (`A0`) to `PD6` (`A6`). Firmware has to follow.
- **MCU area re-laid around the QFN.** C201 / C202 moved up beside the chip. The `DAT` lamp row dropped 1.76 mm and R501 / R502 1.42 mm. JP201 moved up 0.67 mm and the `OPA` pad 0.45 mm. `VPOS1` and `VPOS2_NTC` now take a short hop on the bottom layer.
- **Motor driver** DRV8212PDSGR -> DRV8837DSGR. Same WSON-8 footprint, pins, nSLEEP and IN1 / IN2 logic. JLCPCB had no DRV8212P, and the swap board uses the DRV8837. It is rated 1.8 A with overcurrent from 1.9 A, against 4 A, so the 2.2 A firmware trip and the measured edge timing need a new look.
- **Bus ESD clamp** RCLAMP0521T-ES -> H3V3U10B, same DFN1006-2L footprint. 3.3 V working voltage, 0.3 pF, 20 kV contact. It clamps at 25 V at 5 A, where the old part clamped at 18 V at 4 A. It is a JLCPCB preferred part, so Economic assembly charges no loading fee for it. The five boards of the first order carry the RCLAMP0521T-ES.
- **C305** moves to another 100uF 35V 6.3 x 5.4 mm part (RVT100UF35V167RV0082) that JLCPCB stocks in volume.
- **Every thin-film resistor -> 1 % 100 ppm thick film** from the JLCPCB basic library, same 0603 hand-solder footprints. The shunt stays the 60 mOhm 1 % 50 ppm alloy part. Firmware measures the current zero and `VB` at boot, and identification absorbs the fixed gain error, so the money stays on the shunt and the regulator.
- **Gain 14.88 -> 12.** R407 / R408 6K4 -> 12K, R409 / R410 430 -> 1K, R411 / R412 1K5 -> 3K3. 722 mV/A, about 1.1 mA per LSB, range about -1.5 A to +2.9 A. With 1 % parts the zero spreads about +/-0.3 V board to board. At the old gain that left the 2.2 A firmware trip out of reach on about one board in four. At G = 12 999 boards of 1000 reach +2.4 A.
- **VREF divider** R405 1K6 / R406 820 -> 2K / 1K. `VREF` stays at about 1.08 V.
- **Dividers** 6K4 / 1K6 (ratio 0.20) -> 6K8 / 1K5 (ratio 0.181) on both terminals and `VSNS`. 8.4 V lands at 1.52 V and the rail comes back as `5.53 x tap - 4.53 x VB`. The source resistance and the 100 pF filter are within 5 % of before.
- **`VB` bias** R403 430 -> 470, R404 stays 100. `VB` moves from 0.623 V to 0.579 V.
- The op-amp input pull-ups, `VREF` divider and bias now draw about 8.4 mA from `+3V3`, down from about 11 mA.
- **The other generic parts -> JLCPCB basic lines**, same values and footprints. The 4K7, 100, 10K, 22 and 100K resistors move to the same 0603 thick-film family as the sense chain. C102 1uF moves to an X5R part and C406 - C408 100 pF to another C0G part.
- **6 layers -> 4 layers.** `+3V3` was a tree on the bottom layer and is now a plane on the second inner layer. `VSYS` keeps a region of that layer along the left and bottom edges and in a strip up the right side, where its loads are. The seven nets that ran on the old inner signal layer (`VSNA`, `VSNB`, `ENCA`, `ENCB`, `DRV_EN`, `DRV_IN1`, `DRV_IN2`) run on the bottom layer.
- **Vias out of pads.** 66 vias moved next to their pad with a short stub at 0, 45 or 90 degrees, so the board needs no via fill. Only the thermal vias stay in a pad: two in the driver pad, down to a 2.4 x 3 mm `PGND` patch on the back, and four in the MCU pad. JLCPCB cannot plug a via inside a pad, so these six stay open.
- **Parts turned to make room for those vias.** C401 / C402 and C408 turn 180 degrees, with the `VPOS1`, `VPOS2_NTC` and `VSNS` tracks around them re-laid. The `OPA_N` link under R412 drops 0.85 mm.
- **LEDs -> JLCPCB basic parts.** `3V3` (D101) goes from green to yellow and `DAT` (D201) from blue to green, both in 0805 (KT-0805Y, KT-0805G). There is no basic blue. `STA` (D202) is the basic red 0603 (KT-0603R).
- **Lamp resistors re-picked** for about 2.5 mcd each, the level of the Rev. 2B blue lamp: R101 20K -> 5K1, R201 1K -> 27K, R202 stays 10K. The bus now sinks about 30 uA through the `DAT` lamp, down from 0.7 mA.
- **`VSYS` vias sit in pours.** The 0.8 mm vias at the driver caps, C305, D102 and D103 line up in rows inside a small front `VSYS` pour beside each pad, with no stub tracks. The regulator input is one pour too, over C101, C102 and the VIN and EN pins.
- **LDO turned 180 degrees**, so VIN and EN face C101 / C102 and the output faces the `+3V3` pour and C103. C104 sits right under the BYP pin.
- **Rows and columns of passives aligned.** 44 parts moved by up to 50 um onto shared lines, with their tracks dragged along.
- **Pin headers are soldered by hand.** J201, J301, J401, J402, J403, J501 and JP401 are out of the assembly BOM and the placement file. JLCPCB fits the SMD parts and the three JST connectors.
- **Design rules follow the standard JLCPCB service.** Via hole 0.3 mm minimum, via 0.45 mm minimum, plated through-hole ring 0.15 mm minimum, and a warning for any via hole closer than 0.35 mm to an SMD pad.
- **Probe pad rows swapped.** `VA` / `VB` are now in the top row beside `VP1` / `VP2`, and `IN1` / `IN2` in the bottom row beside `GND`. In that order the driver inputs and the divider taps cross nowhere on the bottom layer, and each net runs through the via beside its probe pad.

### Added

- `C104`, 10 nF on the regulator's BYP pin for lower output noise.
- Two 1.152 mm tooling holes (`H605`, `H606`) for JLCPCB assembly, both over the `VSYS` region.

---

## Rev 2B - 2026-11-18

**Status:** Schematic and layout done, not fabricated yet. The sense chain is what Rev. 2A board #1 and the reworked bench boards already run, now in copper. Board silk reads `Dev V006 Rev. 2B`.

### Removed

- Every DNP experiment footprint: comp caps `Cc1` - `Cc4`, input cap `Ci1`, output cap `Co1`, kelvin filter `Ck1` and VREF shift `Rd3`. Board #1 measured its lowest current floor with the comp caps out, and 0 - 47 pF across the op-amp inputs made no difference.
- `Rk1` / `Rk2` 0R kelvin swap points. The taps run straight from the net ties to Rg1 / Rg2.
- `Rh2` 0R and the `+3V3_DRV` net. The DRV8212P VCC and Ch1 sit straight on `+3V3`.

### Added

- **Op-amp input pull-ups** `Ri1` / `Ri2`, 1K5 0.5 % 25 ppm thin film from `+3V3` to `OPA_P` and `OPA_N`. They lift the input common mode from about 0.06 V to about 0.75 V, off the ramp of the op-amp's offset curve near GND. The Rev. 2A bodges were 1 % thick film, and each 1 % of mismatch against Rg moves the current zero about 0.11 V, so these match the Rg family.

### Changed

- **VREF 0.52 V -> 1.09 V.** Rd2 300 -> 820, one part where board #1 stacked two 1K6. Range is about -1.2 A to +2.2 A at the measured 0.915 V/A.
- **Bus ESD clamp** PESD5V0L1BA (SOD-323, 75 pF) -> RCLAMP0521T-ES (DFN1006-2L, 0.35 pF), so 32 nodes add about 11 pF to the wire instead of about 2400 pF.
- `Rx1` 33 -> 22 Ohm, for faster `DATA` edges at 3 Mbps.
- `Rx2` 10K DNP -> 100K fitted, a weak idle keeper so `DATA` never floats with no host attached. The real pull-up stays at the host end.
- LED resistors picked so the four lamps look about as bright as each other: Rl1 20K -> 68K (`VSYS`, still visible on LinkE 5 V), Rl2 10K -> 20K, Rl3 4K7 -> 1K (the blue `DAT` lamp was too faint), Rl4 4K7 -> 10K.
- The 19 via-in-pad vias at 0.5 mm drill -> 0.4 mm drill, 0.8 mm size. JLCPCB left every 0.5 mm via on the Rev. 2A boards unfilled.
- GND via added at the VREF divider and Dx1's ground path shortened.
- Silk and title blocks take the revision from the `${REV}` project variable.

---

## Rev 2A - 2026-08-02

**Status:** Built and brought up. Board #1 runs an MG90 on 2S through calibration, identification and closed-loop verify; the encoder inputs, Qwiic and `POS2` are not exercised yet. Value changes that need no routing change stay Rev. 2A. Board silk reads `Dev V006 Rev. 2A`.

### Removed

- 74LVC2G241 UART bus buffer and its RX jumper. `DATA` wires directly to the MCU through a 33 Ohm series resistor (`Rx1`), and direction turnaround and RX timing are fully in firmware.
- USB-C and screw-terminal power inputs. Battery (JST-PH) and LinkE 5 V remain, still SS54-OR'd.
- PWM servo header.
- Edge test-point hook rails. Nine 1.0 mm probe pads, most of them in two rows next to the sense network, replace them: ground, op-amp output, both PWM inputs, the three divider taps and the two position channels.
- Second UART. Telemetry rides the `DATA` wire as bounded CRC'd bursts, so there is no telemetry pin, no LinkE TX / RX wiring and no TEL lamp.
- Ferrite bead on the driver logic rail. The DRV8212P VCC (`+3V3_DRV`) now hangs off the MCU's `+3V3` through Rh2, a fitted 0R that keeps the bead as a swap option.
- OPA to CMP2 hardware stall detection. V006 has no comparator units, so protection is layered instead: driver OCP / TSD, a kernel I2t limit that drops `DRV_EN` and latches a user-clearable stall fault, IWDG, and the `DRV_EN` pulldown that kills the bridge on any reset.

### Added

- **Qwiic connector** (I2C, 4K7 pull-ups, 100 Ohm series) for an encoder module, magnetic or quadrature breakout.
- **`VB` bias node** for the motor terminal dividers, so both terminals stay readable while the bridge coasts.
- **Motor encoder flex landing.** J11 is a row of six bare 1.0 mm pads (`GND` / `+3V3` / `ENCA` / `ENCB` / `VNTC_EXT` / `GND`) for the tier-3 IR encoder flex, soldered tin-and-iron. It parallels the J6 encoder pins and adds the on-can thermistor into the JP2 external leg.
- **Second analog position channel.** J5 is 1x04 (`+3V3` / `GND` / `POS1` / `POS2`) for a dual-output transducer; `POS2` shares ADC `A0` (`PA2`) with the NTC through JP2, behind the same 4K7 / 100nF filter as `POS1`. Jump JP2 for the NTC, leave it open for the second channel.
- **DNP experiment footprints** around the current sense block: comp-cap stack (`Cc3`/`Cc4`), kelvin filter (`Ck1`), output cap (`Co1`), VREF shift (`Rd3`), bus pull-up (`Rx2`), plus fitted 0R kelvin series swap points (`Rk1`/`Rk2`).
- ESD clamp (PESD5V0L1BA) on the bus `DATA` line, ahead of the series resistor.
- **Function-family reference designators.** Passives carry a letter for the net they serve rather than a flat number, so `Rv1` and `Cv1` belong to the same divider. See the README.
- QR code on the back silk linking to the board README.

### Changed

- **Current sense reworked for accuracy.** 60 mOhm kelvin-connected shunt (`Rs1`) with net-tie midpoint taps, the only tie between `PGND` and `GND`, and the on-chip op-amp running in bare mode behind an external four-resistor difference network. G = 14.88 (6K4/430) for 893 mV/A, biased at VREF = 0.52 V so both current directions are visible. Precision money goes to the shunt and the Rf / Rg quad; everything downstream is offset that boot calibration eats.
- **Motor terminal sense is now differential and coast-readable.** 6K4/1K6 dividers on both terminals, ratio 0.20, with their bottoms and filter caps returning to the 0.623 V `VB` node instead of GND. Neither the coast diode phase nor a 2S rail clips, so `vA - vB` is real back-EMF and the rail comes back as `5 x tap - 4 x VB`. `VB` is read at boot with the driver parked: with the bridge Hi-Z both taps sit at `VB` itself.
- **`VSNS` moved to its own pin.** `VSYS` is sensed directly through a 6K4/1K6 divider with a 100 pF cap into `A2` (`PC4`), instead of being inferred from a driven terminal. Ratio 0.20 and the same reels as the terminal dividers, so the two chains track and rail minus terminal resolves the bridge drop.
- Bridge decoupling returns to `GND`, not `PGND`, so the chopped motor loop has to cross the shunt instead of bypassing it.
- WCH-LinkE header is 1x03 (5 V / GND / SWDIO) instead of 2x03.
- Encoder input (J6) is ADC-only by design. `PD2`/`PD3` don't carry TIM2 CH1/CH2, so digital encoders go on Qwiic instead. J6 targets an ADC-sampled IR quadrature encoder.
- 4 layers -> 6 layers, 50 x 40 mm, JLCPCB JLC06161H-3313 stackup, ENIG, via-in-pad. The motor path is a zero-via top-layer corridor to a through-hole motor connector.
- `SB1` bootstrap solder bridge became `JP1`. Same one-time `RST_MODE=11` first-boot procedure, and the op-amp `+` input now shares the pin.
- All connectors renumbered. The LED set is now VSYS / 3V3 / DAT / STA.

---

## Rev B - 2026-04-28

**Status:** Validated. Merged in [PR #10](https://github.com/OpenServoCore/open-servo-core/pull/10). In-rev patch: `SB1` bootstrap solder bridge added for the shared `nRST` / `OPN2` pin. Version label unchanged - published files include the patch.

### Fixed (from Rev A)

- VDD / VCC rail label swap.
- Top-row test-point labels.
- Encoder connector labels.
- Battery connector polarity (JST PH 2P).
- TX_EN / UART buffer conflict - added a jumper for RX <-> buffer so UART works without firmware workaround.

### Added

- **Hardware-based stall detection / overcurrent protection** - internal OPA -> CMP2 path. No extra parts.
- **External NTC connector** with onboard / external selection jumper.
- **Traditional PWM servo header** (driven from IN1) for servo identification and measurement.
- **VSNS net** - VSYS measured directly instead of derived from VSNA / VSNB.
- **WCH-LinkE connector**: 5 V pin (replacing the unused RST pin) gated by an SS54 for safety.
- **`SB1` bootstrap solder bridge** (in-rev patch) - `nRST` and `OPN2` share a pin; the bridge breaks the path during `nRST -> GPIO` option-byte programming, then closes for normal current-sense operation. See [Fabrication](README.md#fabrication).

### Changed

- **MCU pin remap:**
  - `ENCA` / `ENCB` selectable between TIM2 and ADC.
  - `ISNS+` / `ISNS-` moved to OPP0 / OPN2 to feed the differential OPA.
  - `STAT` LED moved to a TIM1 channel.
  - `nRST` removed (USER option byte programmed at provisioning; pin freed for OPA / GPIO use).
- Reset button and its RC debounce network removed (nRST gone).
- Board renamed `servo-dev-board-ch32v006` -> `osc-dev-v006` to match the product naming convention.

---

## Rev A - 2026-03-01

**Status:** Built, validated. **Deprecated - do not fab.** Superseded by Rev B. Merged in [PR #5](https://github.com/OpenServoCore/open-servo-core/pull/5).

Initial CH32V006-based dev board. PCBWay-sponsored fab. Brought up and validated end-to-end before known issues and pin-mapping limits drove the Rev B respin.

### Known issues (fixed in Rev B)

- VDD / VCC rail label swap.
- TX_EN pull-up conflict on the half-duplex UART buffer.
- Top-row test-point labels.
- Encoder connector labels.
- Battery connector (JST PH 2P) polarity reversed.
