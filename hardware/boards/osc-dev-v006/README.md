# OSC Dev V006 - Rev. 3A

> **Rev. 3A is not validated yet.** The first boards are on order from JLCPCB. No Rev. 3A board has been built or powered up, so nothing about this revision is proven on hardware.
> The goal of Rev. 3A is cost reduction for JLCPCB fabrication and assembly. It keeps the Rev. 2B circuit and moves it to standard parts: a SOT-23-5 LDO and 1 % JLCPCB basic resistors with re-picked values. The layout is on 4 layers and follows JLCPCB's standard service, with plugged vias and no via fill. Everything measured in this README comes from Rev. 2A board #1, which runs an MG90 on 2S with the earlier values. Position calibration, the position table, motor identification and closed-loop verify all pass on it, and the sense chain is graded in [Measured on board #1](#measured-on-board-1).
> Not exercised yet: the encoder inputs (J402 / J404), Qwiic, and the second position channel. See [Still open](#still-open).
> **Fabricate this at your own risk!**

See [CHANGELOG.md](CHANGELOG.md) for revision history.

This is the OpenServoCore firmware development and validation board. It is built around the CH32V006F8U7 and designed to accept any gutted hobby servo (SG90, MG90, and similar), so firmware can be brought up and characterized against real motor / pot / encoder hardware.

![Front](docs/front.webp)

KiCad render of Rev. 2A, not yet updated for Rev. 3A.

## Overview

- **MCU** - CH32V006F8U7 (RISC-V, 48 MHz, 62 KB flash, 8 KB RAM, QFN-20, 3 x 3 mm). Every pin is used, including the reset pin.
- **Motor driver** - TI DRV8837DSGR (U301). H-bridge with IN1/IN2 PWM. 1.8 A peak, overcurrent trip from 1.9 A, VM up to 11 V. Continuous current is thermally limited on this layout to about 1.4 A at room temperature. That figure was worked out for a ground plane 0.1 mm under the top layer, and the default stackup puts it 0.2 mm down, so treat it as the upper end until the driver temperature is measured. The exposed pad sits on the small `PGND` island and dumps most of its heat through the prepreg into the ground plane. Two vias in the pad take some of it down to a 2.4 x 3 mm `PGND` patch on the back.
- **Current sense** - 60 mOhm kelvin-connected low-side shunt (R414) feeding the MCU's on-chip op-amp in bare mode. An external four-resistor difference network sets G = 12 against a 1.08 V bias, so both current directions are visible. Two pull-ups lift the op-amp inputs to about 0.79 V.
- **LDO** - SPX3819M5-L-3-3 (U101, SOT-23-5) for the 3.3 V logic rail, which is also the ADC reference. +/-1 % output, 2.5-16 V input (20 V absolute max), current limit and thermal shutdown. EN is tied to `VSYS` and C104 (10 nF) sits on the BYP pin. At 191 C/W a 30 mA load at 8.4 V is about 155 mW and a 30 C rise, so keep add-ons on the 3V3 pins light and mind probe slips on the 3V3 headers. The DRV8212P VCC sits on the same `+3V3` as the MCU.
- **Servo bus** - single-wire half-duplex UART on `PC0`, wired straight to the MCU through a 22 Ohm series resistor. No buffer, no TX_EN. Direction turnaround and RX timing are firmware's job.
- **Telemetry** - no dedicated pin. Telemetry rides the `DATA` wire as bounded CRC'd bursts, so there is no second UART on the board.
- **Qwiic** - SH 1.0 mm 4P I2C connector (J202) for an encoder module, either magnetic (I2C) or a quadrature encoder breakout.
- **Power input** - 1S-2S LiPo (3.0-8.4 V) via JST-PH, or the WCH-LinkE 5 V rail. Either or both, OR'd through SS54 Schottkys (about 0.25 V drop).
- **Debug** - WCH-LinkE over the CH32V006 1-wire SWDIO, on a 1x03 header (J201).
- **Position feedback** - potentiometer or analog magnetic encoder on J401, I2C encoder on J202, or an ADC-sampled IR encoder on J402 (pins) or J404 (flex landing).
- **Supply and terminal sense** - `VSYS` measured directly through its own divider, plus both motor terminals referenced to a common bias so back-EMF is readable while the bridge coasts.
- **Temperature** - onboard NTC (TH401) or external NTC (J403), selected with JP401.
- **Board** - 50 x 40 mm, 4-layer 1.6 mm FR4 TG135 on JLCPCB's default stackup (JLC04161H-7628). The inner layers are a `GND` plane and a `+3V3` plane with a `VSYS` region along the left and bottom edges and a strip up the right side. Two 1.152 mm tooling holes for JLCPCB assembly.

### Changed from Rev. 2B

The goal of Rev. 3A is cost reduction for JLCPCB fabrication and assembly. It is a parts and layout change, no new circuit. See [CHANGELOG.md](CHANGELOG.md) for the full list and [Cost at JLCPCB](#cost-at-jlcpcb) for what it comes to.

- LDO HT7533-1 (SOT-89) -> SPX3819M5-L-3-3 (SOT-23-5), 1 % with a stated drift.
- MCU CH32V006F8P6 (TSSOP-20) -> CH32V006F8U7 (QFN-20). Same chip in a smaller package, and the part the swap board uses. Four ADC inputs moved to other pins, see [MCU pinout](#mcu-pinout).
- Motor driver DRV8212PDSGR -> DRV8837DSGR. Same footprint, pins and logic, and the part the swap board uses. It is a 1.8 A driver, so see [Still open](#still-open).
- Every thin-film resistor -> a 1 % JLCPCB basic 0603 part. The shunt stays.
- The other generic resistors and the 1uF and 100pF capacitors -> JLCPCB basic parts, same values and footprints.
- LEDs -> JLCPCB basic parts. The `VSYS` lamp is gone, which leaves three. `3V3` is yellow and `DAT` is green, both 0805. `STA` stays red in 0603. The lamp resistors are re-picked for the new parts.
- 6 layers -> 4. `+3V3` moves from a bottom-layer tree into the second inner layer, and the signals that ran inside the board now run on the bottom.
- Vias moved out of the pads, so the board needs no via fill. The thermal vias in the driver pad and the MCU pad are the only ones left in a pad, and they stay open.
- The `VA` / `VB` and `IN1` / `IN2` probe pads swapped rows.
- Gain 14.88 -> 12, so the range grows to about -1.5 A to +2.9 A and the 2.2 A trip is reachable with 1 % parts.
- Dividers 6K4 / 1K6 -> 6K8 / 1K5, `VB` bias 430 / 100 -> 470 / 100.
- JLCPCB fits the SMD parts and the three JST connectors. The pin headers (J201, J301, J401, J402, J403, J501, JP401) are left to solder by hand.
- Two tooling holes (H605, H606) for JLCPCB assembly.
- Firmware needs its own board constants for Rev. 3A. Boards built as Rev. 2A keep theirs.

### Changed from Rev. 2A

Rev. 2B puts the bench rework of the Rev. 2A boards into copper. See [CHANGELOG.md](CHANGELOG.md) for the full list.

- Op-amp input pull-ups (R411 / R412) lift the input common mode to about 0.75 V.
- `VREF` moves to 1.09 V with a single R406.
- No DNP footprints left. The comp caps, input and output caps, kelvin filter, kelvin 0R swap points and the driver VCC 0R are gone.
- Low-capacitance bus ESD clamp, 22 Ohm `DATA` series resistor and a 100K idle keeper.
- LED resistors picked so the lamps look about as bright as each other.
- Via-in-pad drills of 0.4 mm max, so JLCPCB fills every one.

### Changed from Rev. B

Rev. 2A was a big respin. Here is what changed:

- The 74LVC2G241 UART buffer is deleted. The bus `DATA` line connects straight to the MCU through a 33 Ohm series resistor (R501), and RX timing moved fully into firmware.
- Current sense is reworked around the CH32V006's on-chip op-amp: kelvin shunt, external difference network, and a VREF bias for bidirectional current.
- Motor terminal sense divider bottoms return to a bias node (`VB`) instead of GND, so both terminals stay readable during coast.
- `VSNS` is back, on its own pin, as a direct divider off `VSYS`.
- USB-C and screw-terminal power inputs are dropped. Battery and LinkE 5 V remain.
- The PWM servo header is dropped. Qwiic (I2C) is added.
- The edge test-point hook rails are replaced by nine 1.0 mm probe pads, most of them in two rows next to the sense network. See [Test points](#test-points--probing).
- 4 layers to 6 layers, and all connectors are renumbered.

## MCU pinout

CH32V006F8U7, QFN-20. The "Function used" column is what the board wires the pin for.

Rev. 3A swapped four ADC inputs against Rev. 2B to make the QFN routable. The terminal taps `VSNA` / `VSNB` are now on `A0` / `A1`, and the position channels `VPOS1` / `VPOS2_NTC` on `A5` / `A6`.

|Pin|Port|Net|Function used|
|---|---|---|---|
|1|`PD7`|`RST`|`nRST` from the factory. After the option byte flip it becomes the op-amp `+` input (`OPP1`) through JP201. See [First boot](#first-boot).|
|2|`PA1`|`VSNB`|ADC `A1`, motor terminal B sense.|
|3|`PA2`|`VSNA`|ADC `A0`, motor terminal A sense.|
|4|-|`GND`|`VSS`.|
|5|`PD0`|`OPA_N`|Op-amp `-` input (`OPN1`), difference network summing node.|
|6|-|`+3V3`|`VDD`.|
|7|`PC0`|`DATA`|USART1 TX (remap 3), half-duplex (HDSEL) servo bus. Also TIM2 CH1 (remap 4) as the input of the bus break wake.|
|8|`PC1`|`SDA`|I2C1 SDA, Qwiic (J202).|
|9|`PC2`|`SCL`|I2C1 SCL, Qwiic (J202).|
|10|`PC3`|`DRV_EN`|GPIO to the DRV8837 nSLEEP. A 10K pulldown (R301) keeps the driver asleep at reset.|
|11|`PC4`|`VSNS`|ADC `A2`, `VSYS` supply divider.|
|12|`PC5`|`DRV_IN2`|TIM1 CH2 (remap 8), H-bridge PWM.|
|13|`PC6`|`DRV_IN1`|TIM1 CH3 (remap 8), H-bridge PWM.|
|14|`PC7`|`STAT`|STAT LED, active low, driven as a plain GPIO. The only firmware-driven lamp.|
|15|`PD1`|`SWDIO`|1-wire debug, 100 Ohm series (R207) to J201.|
|16|`PD2`|`ENCB`|Encoder B. ADC `A3`, analog quadrature sampling.|
|17|`PD3`|`ENCA`|Encoder A. ADC `A4`, analog quadrature sampling.|
|18|`PD4`|`OPA_OUT`|Op-amp output (`OPO0`). The same pin is ADC `A7`, which samples it.|
|19|`PD5`|`VPOS1`|ADC `A5`, position channel 1: pot wiper or the first transducer output (RC-filtered).|
|20|`PD6`|`VPOS2_NTC`|ADC `A6`, position channel 2 for a dual-transducer sensor, or the NTC divider when JP401 is jumped.|
|21|-|`GND`|Exposed pad, a second `VSS`. Four open vias tie it to the ground plane.|

TIM1 runs center-aligned PWM on IN1/IN2 at 20 kHz, and its update event triggers the ADC scans at the counter crest and trough (see [PWM and ADC timing](#pwm-and-adc-timing)). Remap 8 puts TIM1 CH4 on `PC7`, but CH4's output stays off (its compare starts the ADC's injected group) and STAT is a GPIO.

## Connectors

All 2.54 mm pin headers are vertical through-hole.

### Battery - J101

JST-PH 2P horizontal. **1S-2S LiPo only (3.0-8.4 V).** The DRV8837 caps the safe motor rail at 11 V, so 3S is not supported. This input is OR'd into `VSYS` through an SS54 (D102), so it coexists with LinkE power.

### WCH-LinkE - J201

1x03 pin header (2.54 mm) for the WCH-LinkE programmer / debugger.

|Pin|Net|Notes|
|---|---|---|
|1|`VPROG`|LinkE 5 V rail, OR'd into `VSYS` through an SS54 (D103).|
|2|`GND`||
|3|`SWDIO`|1-wire debug, through a 100 Ohm series resistor (R207).|

Three pins is the whole header now. Telemetry rides the servo bus, so the LinkE's TX / RX are not connected to anything.

Plugging in the LinkE alone is enough to power the board. Very handy for firmware-only sessions.

### Qwiic - J202

SH 1.0 mm 4P (GND / +3V3 / SDA / SCL), standard [Qwiic](https://www.sparkfun.com/qwiic) pinout. 4K7 pull-ups (R203 / R204) sit on the MCU side, and 100 Ohm series resistors (R205 / R206) sit between the MCU and the connector.

This one is meant for an encoder module rather than generic sensors: an I2C magnetic encoder (MT6701 / AS5600 breakout) or a quadrature encoder adapter. The board has no hardware quadrature counting (see J402), so Qwiic is the flexible stand-in for it. I2C1 is polled.

### Motor - J301

1x02 pin header carrying `MOT_A` / `MOT_B` straight off the DRV8837 outputs. Through-hole, so the high-current path stays zero-via.

### Position - J401

1x04 pin header, `+3V3` / `GND` / `POS1` / `POS2`. It takes:

- The gutted servo's **potentiometer** on `POS1`. Excitation comes from `+3V3` and the wiper goes into `POS1`. Excitation and ADC reference share the same rail, so the reading is ratiometric and supply drift cancels out.
- An **analog-output magnetic encoder** (e.g. MT6701 in ratiometric analog mode) as a drop-in pot replacement on the same first three pins.
- A **dual-output transducer** (sin / cos style, the tier-2 sensor) on `POS1` and `POS2`. `POS2` shares its ADC pin with the NTC, so leave JP401 open in this mode; the on-board temperature reading is given up for the second channel. Both channels sit behind identical 4K7 / 100nF filters (R401 / C401 and R402 / C402) so the pair stays phase-matched.

With a pot or a single-output encoder, leave `POS2` unconnected and jump JP401 for the NTC. For a digital magnetic encoder use Qwiic (I2C) instead.

### Encoder - J402

2x02 pin header. `+3V3` / `GND` on one row, `ENCA` / `ENCB` on the other, going into ADC channels `A4` / `A3`. Silk reads `QA` / `QB` for the two phases.

This is a future expansion connector for an ADC-sampled custom IR quadrature encoder, in the style of [ServoProject](https://github.com/adamb314/ServoProject). The analog A/B phases get oversampled and interpolated for sub-count resolution. Hardware quadrature counting is not possible here since `PD2` / `PD3` don't carry TIM2 CH1/CH2, so I never considered it. A digital encoder belongs on Qwiic instead.

### Motor encoder flex - J404

Six bare pads at 1.0 mm pitch for the motor-shaft encoder flex, attached tin-and-iron: the flex fingers are pre-tinned, laid on the pads and pressed with an iron, then hot glue over the pad row takes the strain. The footprint pair (`Flex_Landing_1x06_P1.0mm` on the board, `Flex_Fingers_1x06_P1.0mm` on the flex) lives in the shared library, and the same landing goes on the swap board, so the dev board rehearses the real attach. Pin 1 is at the bracket mark.

|Pin|Net|Notes|
|---|---|---|
|1|`GND`|Outer ground, guards the pair.|
|2|`+3V3`|Emitter and phototransistor supply.|
|3|`ENCA`|IR sensor A, ADC `A4`. Same net as J402. Silk `QA`.|
|4|`ENCB`|IR sensor B, ADC `A3`. Same net as J402. Silk `QB`.|
|5|`VNTC_EXT`|Thermistor on the motor can, into the external leg of JP401. The divider resistor sits on the flex. Silk `NTC`.|
|6|`GND`|Outer ground.|

J402 and J404 are the same encoder input in two shapes: pins for a wired breakout or the bench coupon, the landing for the flex. Populate one.

### External NTC - J403

1x03 pin header, `VNTC_EXT` / `+3V3` / `GND`, for an external NTC thermistor or temperature sensor. Select it with JP401. The `+3V3` pin is there so the external part can bring its own pull-up or supply: a bare thermistor divides against a resistor on the connector, a sensor with a driven output just takes the rail. R413 10K serves the internal TH401 leg only, so nothing on the board loads the external node. The firmware's NTC constants (10K pull-up, 10K / 3950 part) describe the onboard divider, so a bare 10K / 3950 thermistor on J403 takes the same conversion when a 10K from the J403 `+3V3` pin to `VNTC_EXT` divides against it.

### Servo TTL bus - J501 / J502 / J503

OpenServoCore talks over a single-wire half-duplex UART, the same electrical layer as a TTL servo bus. Three wires only (`GND` / `V+` / `DATA`), the same pin count as a hobby servo cable. The wire protocol on top is **osc-native**, OSC's own break-framed protocol built for sub-$0.20 MCUs ([spec](../../../docs/osc-native-protocol.md)).

Three connectors share the same nets. Pick whichever fits your wiring:

- **J501** - 1x03 pin header for breadboard / daisy-chain wiring.
- **J502, J503** - JST-PH 3P vertical for cables.

Pin order is `G` / `V` / `D` with `V` in the center, so a reversed bench header only swaps `DATA` and `GND`, never power.

The powered board feeds `VSYS` onto `V+` to power downstream boards over the same cable. On the `DATA` line the order is connector, then ESD clamp (D501, H3V3U10B, 0.3 pF), then the 22 Ohm series resistor (R501), then the pin. R501 is 22 Ohm rather than the usual 100 Ohm because `DATA` is the one line where edge speed matters at 3 Mbps over a whole chain, and the clamp does the protection work.

R502 is a 100K idle keeper to `+3V3`, so `DATA` never floats with no host on the wire. It is too weak to be the bus pull-up, which lives at the host end.

**`V+` is `VSYS` directly, unprotected.** Anything you daisy-chain to the bus must tolerate the upstream board's full input voltage (up to 8.4 V at 2S full charge).

## Jumpers

### Bootstrap - JP201 (solder jumper)

This jumper bridges the op-amp `+` input network (`OPA_P`) onto the shared `nRST` / `OPP1` pin (`PD7`). It ships open on fresh boards and gets closed as the last step of [first boot](#first-boot). Current sense is inactive until it is closed.

### NTC source select - JP401

1x03 pin header, silk `EX` / `NTC` / `IN`. The center pin is the common signal routed to ADC `A6` through R402 / C402. Jump it to either side, or leave it open:

- `NTC` to `IN` uses the onboard R413 / TH401 divider.
- `EX` to `NTC` uses the external thermistor on J403.
- Open: the pin is position channel 2 (`POS2` on J401) and there is no temperature reading.

## Current sense

Motor return current flows through R414 (60 mOhm, 1 %, 50 ppm, 1206) between `PGND` and `GND`. R414 is the only tie between the two grounds, so every amp of motor return has to cross it. Net-tie kelvin taps (NT401 on the `PGND` pad, NT402 on the `GND` pad) feed the MCU's on-chip op-amp, which runs in bare mode behind an external four-resistor difference network.

- **Gain.** R407 / R408 12K over R409 / R410 1K gives G = 12. With the 60 mOhm shunt and the `VREF` divider's source resistance that is 722 mV/A at the ADC, about 1.1 mA per LSB.
- **Input common mode.** R411 / R412 (3K3) pull `OPA_P` and `OPA_N` up from `+3V3` to about 0.79 V. Without them the inputs sit at about 0.06 V, and WCH AN24000 gives a flat offset only from 0.6 V to VDD - 0.6 V. Each 1 % of mismatch between a pull-up and its gain resistor moves the current zero about 0.09 V. The parts are 1 %, so the zero spreads about +/-0.3 V board to board, and firmware measures it at boot.
- **Bias.** The amplifier references `VREF` = 1.08 V (R405 2K from `+3V3` over R406 1K, decoupled by C405), so negative current from regen or reversal is visible too. The usable range is roughly -1.5 A to +2.9 A nominal, the top set by the amplifier's output ceiling near VDD - 0.16 V. With every resistor at 1 %, 999 boards of 1000 still reach +2.4 A, above the 2.2 A firmware trip. On Rev. 2A board #1 the rest output sits about 0.15 V under `VREF`, the op-amp's input offset times its noise gain and inside the part's spec. The offset drifts with board temperature (see [Measured on board #1](#measured-on-board-1)), so firmware measures the rest at boot and keeps tracking it whenever the shunt carries no current: torque off, a brake or coast, and the brake half of a slow-decay drive. The Rev. 2A schematic had R406 300 for a 0.52 V `VREF`. Board #1 and the reworked bench boards run 1K6 in parallel with 1K6, 1.075 V on a meter.
- **No compensation or input caps.** Board #1 measured its lowest current floor with the 22 pF comp caps out, and 0 - 47 pF across the inputs made no difference, so there are no footprints for them. If a layout ever rings, 22 pF across R408, with a matching one across R407, is the fix.

The kelvin taps run straight from NT401 / NT402 into R409 / R410.

Precision money goes to the shunt (1 %, 50 ppm) and the regulator (1 %, it is the ADC reference). The feedback and gain quad (R407, R408, R409, R410), the pull-up pair (R411 / R412) and the dividers are 1 % 100 ppm thick film from the JLCPCB basic library. Their mismatch is a fixed zero and a fixed gain error per board. Firmware measures the zero at boot and tracks it, and motor identification absorbs the gain. What is left is drift with temperature, and numbers typed in absolute amps or volts, which carry about 1.6 % from the network and the shunt.

This is still a swap-and-measure board, so the populated values are a starting point. It ships with no DNP footprints though. Every experiment from Rev. 2A is settled, and other values swap onto the fitted pads.

The shunt itself has no alternate footprint. Other values (22 to 150 mOhm, all 1206) swap onto R414's own pads, so the kelvin taps never move. A second shunt in parallel would split the current by pad and trace resistance and break the symmetric entry, so there is no pad for one.

The DRV8837's own OCP / TSD is the first protection layer. OCP trips somewhere between 1.9 A and 3.5 A, which is inside the range the sense chain reads and can come in under the 2.2 A firmware trip. An MG90 stalls at about 1.7 A on 8.4 V, just under the lowest trip point, so its hard stall lands on TSD first and the driver hiccups until firmware drops `DRV_EN`. A bigger motor trips OCP before that. The bridge then switches off after about 1 us and tries again every 1 ms, in pulses the ADC will not see. V006 has no comparator units, so the rest is firmware: a kernel I2t limit drops `DRV_EN` and latches a stall fault that only the user can clear, IWDG covers hung firmware, and any reset kills the bridge through the R301 pulldown.

## Other sensing

### Motor terminal voltage

`MOT_A` / `MOT_B` go through R415 / R417 (6K8) into ADC `A0` / `A1`, with R416 / R418 (1K5) and C406 / C407 (100 pF) returning to `VB` instead of `GND`.

`VB` is a 0.579 V bias node (R403 470 / R404 100 from `+3V3`, bulk C403 10uF and C404 100nF). The divider ratio is 0.181, so a tap reads `0.181 x terminal + 0.819 x VB`:

- A 2S rail at 8.4 V taps about 1.99 V, well inside the ADC range.
- During coast, the free terminal sits a diode below `PGND` or a diode above `VSYS`. At -0.9 V the tap is still 0.31 V, and at 9.3 V it is 2.15 V, so neither phase clips.

That is the point of the bias: both terminals stay readable while the bridge coasts, so `vA - vB` is real back-EMF rather than a rail-clamped stub. The rail comes back as `5.53 x tap - 4.53 x VB`.

`VB` is read at boot with the driver parked. With the bridge Hi-Z no current flows in either leg, so both taps sit at `VB` itself and firmware recovers the bias with no extra pin. If the two taps disagree by more than 64 counts, the nominal stands in (719 counts with these values). The bias also shifts with drive current, since the divider bottoms inject into the `VB` node against its own 82 Ohm source impedance: about +70 mV at full duty on a 2S rail, which the 0.181 ratio turns into 0.3 V on a single-terminal reading. Firmware keeps the boot value and does not track that shift. The back-EMF path reads `vA - vB`, which is immune, and since both terminals are measured, a host that needs one terminal's absolute voltage under drive can correct `VB` from the two taps with one multiply-add.

### Supply voltage

`VSYS` has its own divider straight to `GND`: R419 6K8 / R420 1K5 with C408 100 pF, into ADC `A2`. Divide by 5.53, so 8.4 V lands at 1.52 V. Same reels and the same phase as the terminal dividers, so the two chains track each other and rail minus terminal resolves the bridge drop instead of disappearing into a ratio disagreement.

### Position

Two channels with the same filter. `POS1` goes through R401 4K7 and C401 100nF into ADC `A5`. `POS2` goes through R402 4K7 and C402 100nF into ADC `A6`, the node JP401 also drives, so it is either the second transducer output or the NTC, never both.

### Temperature

R413 10K pulls up against the onboard 10K / 3950 TH401 on the internal leg of JP401. JP401 routes that divider (or the external thermistor on J403) onto the shared `A6` node, where C402 100nF is the filter for every source; R402 is only in the `POS2` path.

## Measured on board #1

Everything here is from Rev. 2A board #1, reworked close to the Rev. 2B sense chain (G = 14.88, 1.5k input pull-ups, 1.10 V `VREF`, 6K4 / 1K6 dividers, comp caps out, 47 pF left on Ci1) with the HT7533-1 regulator. Rev. 3A changes the gain, the dividers and the regulator, so every scale, floor and the settle gain below belongs to the earlier values, and Rev. 3A gets its own pass once built. Board #1 also carries the DRV8212P, so the edge timing and the in-drive zero below are that driver's.

Rev. 2A board #1 on a 2S LiPo, first against a 3.7 Ohm resistor grid (4.4 Ohm at J301 with its cable), then with an MG90 fitted. The grid figures come from [notebook 10](../../../notebooks/10-sense-chain-boards.ipynb), which grades the chain against board D (the bodged Rev. B rig), and the back-EMF figures from [notebook 11](../../../notebooks/11-back-emf-on-rev-2a.ipynb). The constants a capture is read with live in the `dev-v006-2A` entry of [`notebooks/oscnb/boards.py`](../../../notebooks/oscnb/boards.py), and the ones the servo runs with in the board's [`board.toml`](../../../firmware/boards/osc-dev-v006/board.toml). Those two are the authority; the tables below quote them. Source columns cite notebook sections as `nb10 sec 8`.

Ticks are 48 MHz TIM1 ticks (20.8 ns). The PWM half-period is 1200 ticks, so a drive window of `h` ticks is `h / 1200` duty.

### PWM and ADC timing

|Item|Value|Source|
|---|---|---|
|PWM|Center-aligned, ARR 1200 at 48 MHz, 2400 ticks a period: 20 kHz.|`servo-ch32/src/cfg/chip.rs`|
|ADC clock|24 MHz (HCLK / 2).|`servo-ch32/src/hal/clocks.rs`|
|Aperture|13.5 ADC clocks on every channel. A conversion is 26 clocks: 1.083 us, 52 ticks, 0.92 Msps.|`cfg/chip.rs`, nb10 sec 8|
|Trigger|TIM1 CH4 (CCR4 = ARR - 52) starts a two-conversion injected group before the crest, the low-side tap (tap B forward, tap A reverse), then the shunt; its end, 56 ticks past the crest, is the kernel tick. TIM1 update (TRGO) at the counter crest and at the trough starts the two regular scans a period; the crest's lands during the injected group and runs right behind it.|`providers/sensors/scan.rs`|
|Scan order|high tap, low tap, shunt, pos, vbus, ntc: vmA before vmB forward, vmB before vmA reverse. The order follows a direction flip from the trough scan after the tick that writes it, or a period later when that tick reaches the swap outside the idle gap. The chip's 1.2 V reference is not scanned: boot reads it once, alone, at 239.5 cycles.|`board.toml`, `providers/sensors/scan.rs`, `runtime/init.rs`|
|Sample closes from the crest|Injected: low-side tap -21, shunt +31. Crest scan: high-side tap +87, its own low-side tap +139 and shunt +191, neither read, pos +243, vbus +295, ntc +347. Trough scan, from the trough: high-side tap +31, low-side tap +83, shunt +135 (the zero tracker's sample). The same in both directions. The ADC's 2-clock trigger delay included; the crest scan's instants assume its start 4 ticks behind the injected group's end, which the reference manual states only as a postponement.|`providers/sensors/scan.rs`|

The bridge runs slow decay, so the drive window is centered on the crest and the crest's samples read the driven half.

**Why 24 MHz, not 48.** With the ADC's low-power comparator buffer on, a bit trial at 48 MHz gets 20.8 ns and the buffer does not settle. A pot sweep on board D reported 63% of the codes the wiper crossed at 48 MHz against 96% at 24 MHz, with the 55 codes under 1024 unreachable. The aperture cannot shrink either: 3.5 and 7.5 clocks run a slot at 1.5 and 1.2 Msps, which datasheet Table 3-23 rates only from VDD 4.5 V, and the MCU rail here is 3.3 V.

### Current sense

|Quantity|Design|Board #1|Source|
|---|---|---|---|
|Scale|1108.5 counts/A, 0.902 mA per count|Amplifier and ADC +0.5% (-0.7 to +2.3%): 93-94 mV on a meter across R414 during a 100% grid lap, against 93.3-95.1 mV from the chip's current times 60 mOhm.|`boards.py` `current_chain_scale_measured`, nb10 sec 7|
|Rest output|1.10 V (`VREF`)|About 0.15 V under `VREF` torque off at room temperature: 0.37 V over the original 0.52 V `VREF`. Offset, tracked by firmware.|board #1 bringup|
|Rest drift|-|Normal mode: 1178 counts at 28 C, 1174 at 44 C, 1170 at 60 C, about -0.25 counts/C. High-speed mode, measured earlier over the 0.52 V `VREF`: 467 counts at 28 C, 398 at 43 C, 260 at 60 C. The on-chip op-amp has no drift spec.|board #1 bench|
|In-drive zero|-|10 counts over the torque-off rest: the DRV8212P's own supply current returns through R414 once the driver wakes.|nb11 sec 1|
|Rest noise|-|1.28 counts RMS (1.15 mA). Board D 1.7.|`rest_current_noise_measured`, nb10 sec 3|
|Step response|-|Half-way 48 ticks (1.00 us) after the ON compare, then a 13.1-tick (273 ns) exponential and a slow tail, 3.3% at half-way +48 ticks and 0.7% at +96. High-speed mode was 44 ticks, 10.1 ticks and 2.6%, with the same 0.7%. Steepest about 2.4 V/us.|bringup `captures/winding-r/c0` bursts, shunt over the terminal difference|
|Settled to 1%|-|156 ticks (3.25 us) after the ON compare, always approached from below. Measured in high-speed mode; normal mode's tail matches it within 0.1% from 130 ticks.|`shunt_settle_measured`|
|Crest honest to 3%|-|From 7% duty on the 2S grid. Board D 15%.|`crest_floor_measured`, nb10 sec 5|
|ON pulse against the command|DRV8212P dead time 500 ns (24 ticks) typ|30 ticks short at half height on the grid. On the MG90, 10-15 ticks short at about 0.1 A and 20-25 at 0.2 A and up.|nb10 sec 8.1, nb11 sec 4|

**Op-amp temperature.** The op-amp runs in its normal mode. High-speed mode is off in firmware with no switch to turn it on: it gives up the factory offset trim (WCH AN24000), and on board #1 that cost more than the bandwidth bought. Board #1 drove the 3.7 Ohm grid at four DC levels, 54 to 99 mV across R414 on a meter, at room (28 to 30 C board), 44 C and 60 C, then at room again, once per mode. The data is `captures/winding-r/c0` in the osc-dev-v006-bringup repo.

|Mode|Gain, room to 60 C|Zero, torque off|In-drive offset|
|---|---|---|---|
|Normal|-0.26%, back within 0.1% at room again|1178 to 1170 counts|About +10 counts, steady|
|High-speed|+0.8% at 44 C, +4.3% at 60 C|1106 to 916 counts|21 counts at room to 46 at 60 C, level-dependent|

High-speed mode bends above 43 C. In normal mode the meter reads 1110.9 counts/A through zero at room, +0.22% on the 1108.5 design. Counts per level fall 0.4% from 54 to 99 mV, which looks like compression but is the +10-count step between the torque-off zero and the in-drive zero (see In-drive zero above), spread over the levels by a fit through the torque-off zero. The winding-R ladder holds within 1% of its 30-40% reference from 15% duty and within 3% from 10%, in both modes at every temperature: tap B's sample timing sets that floor, not the op-amp. A firmware change to the tap sampling is in progress.

**Window floor.** The firmware reads a current only when the drive window is at least `i_window_min_ticks` wide. Uncorrected, the grid's crest sample reads low under every floor, never high. In normal mode, from the high-speed grid ladder (nb10 sec 8.2) times the measured ratio between the modes:

|Within|Window|Duty|
|---|---|---|
|1%|125 ticks|10.4%|
|2%|88 ticks|7.3%|
|3%|72 ticks|6.0%|
|5%|58 ticks|4.8%|

The board runs at 64 ticks (5.3% duty): a slightly low reading beats no reading. On top of that, `i_settle_gain` multiplies every window-valid current by the inverse of the step response at its sample instant, in 21 Q15 bands of 8 ticks from 40 ticks (x1.133) to 208, unity past that. In normal mode the grid ladder reads about 4.5% low at 60 ticks and 1.1% at 120, settled from about 208, the same in both drive signs. The table is the high-speed one, which put every grid rung from 60 to 300 ticks within 0.16%, times the ratio between the modes; that predicts every rung from 64 ticks within 0.5%. Telemetry's `current_raw` and `current_trough` and the bias tracker stay raw.

Two things the gain cannot remove:

- **The motor's edge spike.** The MG90 carries about 10 nF at its terminals, and the high side charges it through the shunt at every turn-on. Under about 72 ticks that reads a fixed few counts high, 10-15% of a 30-count current at the 64-tick floor. It is additive, so no gain removes it, and under about 48 ticks a stalled MG90 reads high overall.
- **The bias tracker's reach.** The in-drive zero is learned only from brake troughs of at least 960 ticks (`bias_brake_min_ticks`, up to 20% duty), because the amplifier's tail after a pulse holds a shorter trough above rest. That tail was measured on board D and carried over.

### Terminal voltage and back-EMF

|Quantity|Board #1|Source|
|---|---|---|
|Tap difference|4.028 mV at the terminals per count of `vA - vB` (r = 5), bias free.|`boards.py`|
|One terminal|`5 x tap - 4 x VB` in counts. A driven-low terminal reads 618 counts, not 0.|`boards.py` `term_v`, nb11|
|`VB` at rest|Taps 769.8 and 771.0 counts against 772.8 nominal (tap A 620 mV).|nb10 sec 3|
|`VB` under drive|With tap B disconnected from its terminal, it read the node itself: +68 mV (84 counts) at the forward 100% rung, against +67 mV from the 81 Ohm source.|nb10 sec 9|
|Tap A rest noise|0.86 counts, 3.5 mV at the terminal.|nb10 sec 3|
|Low-side path|0.218 Ohm on the A side: switch, shunt and copper.|nb10 sec 5.1|
|Window edge|The terminal starts to fall 8.5-9 ticks after the OFF compare. With the high-side tap at +83 and the injected low-side tap at -37, the high side read the window from about 74 ticks, the low side from about 90, and the trough scan's low-side tap, then at +135, from about 126. Not measured at +87 and -21.|nb10 sec 8.4, bringup `captures/winding-r/injb`|
|Coast EMF|1.24 mV per ripple Hz both ways on the MG90. Board D 1.21-1.23.|nb11 sec 3|
|Low-duty over-read|The 15% rung reads 3.0% (forward) and 3.6% (reverse) high against a `Ke` fitted on 25-30%. Board D 7.7-7.8% on the same motor.|nb11 sec 3|

`v_window_min_ticks` is 93 (7.7% duty), read with the low-side tap 37 ticks before the crest and the high-side tap at +83. The low-side tap's floor is its rise after the ON edge: on the grid, forward drive reads R within 1.1% from 84 ticks, against 3.8% high at 96 when tap B sat in the scan's third slot. Reversed, with tap B sampled early as the high side, the same ladder read 3-5% high from 96 to 180 ticks against the 30-40% rungs: the early sample catches the high side's post-edge overshoot. So the taps swap with the drive direction, the low side always early and the high side always late, and the same ladder then reads R within 0.9% from 96 ticks in both directions. At -21 and +87 the same rule gives the low side about 77 ticks (21 + the 42-tick ON lag + 14 of settle) and the high side about 73 (87 less the OFF edge's 14-tick lag); the floor stays at 93 until the ladder is read at those instants. The coast reading says the terminal chain reads the EMF as well as board D's; the low-duty over-read is the drive pulse coming out shorter than commanded, which a crest sample cannot see (11-16 ticks explains all of it on the MG90). The back-EMF observer's floor (`bemf_window_min_ticks`) is the taps' own, 93 ticks: it reads wherever both terminal taps read, and under it the back-EMF is void.

### Supply voltage

|Quantity|Board #1|Source|
|---|---|---|
|`VSNS` scale|Ratio 5 (R419 6K4 / R420 1K6 to `GND`): 4.028 mV at `VSYS` per count.|`board.toml`, `boards.py`|
|Pack voltage|`VSYS` + 0.25 V at rest, the firmware's `rail_drop_mv` for the SS54.|`board.toml`|
|2S under load|7.73 V at rest, 7.40 V at the grid's 100% rung: 0.21 Ohm of pack, diode and wiring.|nb10 sec 7|
|Rest noise|3.8 mV.|nb10 sec 3|

### Temperature

TH401 (10K / 3950 to `GND`) under R413 10K reaches `A0` with JP401 on `NTC`-`IN`. An external 10K / 3950 on J403 reads the same way under a 10K pull-up to `+3V3`, with JP401 on `EX`-`NTC`. Firmware publishes `ntc_raw` counts only, and the host converts:

R = 10K x raw / (4095 - raw), T = 1 / (1 / 298.15 K + ln(R / 10K) / 3950) - 273.15 °C

as `ntc_c` in [`oscnb/thermal.py`](../../../notebooks/oscnb/thermal.py) does. An external NTC taped to the MG90's can logged it every minute through the overnight rest series in `notebooks/telemetry/mg90-a__dev-v006-2A__2s__rest` (`ambient.csv.gz`).

### Position

The pot is ratiometric on `VDD`, so reference drift cancels, and the 24 MHz ADC clock above is what keeps the pot's codes (96% of those crossed, against 63% at 48 MHz). Calibration, the position table and identification are per servo and stored on it. On board #1 the MG90's table moves slowly with running ([notebook 12](../../../notebooks/12-pot-table-free-vs-governed.ipynb)), so recalibrate from time to time.

### Still open

- Board power draw (idle, torque off) is unmeasured.
- `VDD` on board #1 is not metered. Absolute volts and amps use the declared 3.300 V; board D measured 3.28 V.
- No meter lap on the terminals or the rail, and no grid dataset with both taps live: the terminal chain against a meter, the B-side low path and drive-direction symmetry are ungraded.
- The settle gain's truth checks: a normal-mode grid ladder with the table on, whether the slow tail scales with the step (grid bursts at about 13 and 40 Ohm), and a stalled motor ladder against a series meter. The table gets tuned if they disagree.
- The MG90 terminal capacitance behind the edge spike is inferred from the current, not metered.
- Every floor figure is on 2S; the LinkE 5 V supply is not characterised.
- The encoder inputs (J402 / J404), Qwiic and `POS2`.
- Rev. 3A itself: not built. None of the figures above are on its copper or its values, and firmware has no Rev. 3A board constants yet.
- Firmware has to follow the ADC pin swap. It still reads the motor terminals on `A5` / `A6` and the position channels on `A1` / `A0`, which is the Rev. 2B wiring. On a Rev. 3A board those two pairs are the other way round.
- Rev. 3A fits the DRV8837 in place of the DRV8212P. Its overcurrent can trip from 1.9 A, under the 2.2 A firmware trip, so the trip level has to be picked again. The ON pulse, edge lag and settle figures were measured on the DRV8212P and need a new pass.
- Six thermal vias sit inside a pad, two in the driver pad and four in the MCU pad. JLCPCB cannot plug a via there, so they stay open and some solder can run into them at reflow. Every other via clears its pad by 0.35 mm, measured from the hole. Measured from the via copper, most vias sit 0.20 to 0.22 mm from their pad, and JLCPCB does not say which edge its rule means.
- The board has no fiducials. Economic assembly does not need them, but Standard assembly would.
- The 1.4 A continuous figure for the driver was worked out for a 0.1 mm prepreg. The default stackup has 0.2 mm, so measure the driver temperature under load on the first board.
- The back QR code has bottom-layer tracks and about fifteen vias under it. Check that it scans on the first board.
- The settle gain table was measured at a noise gain of 20. Rev. 3A runs the amplifier at about 16.6, so the table has to be measured again.
- The SPX3819 datasheet names electrolytic and tantalum output capacitors only. The board gives it ceramics, so check the `+3V3` rail for ringing on the first article.

## Reference designators

References are numbered by schematic sheet, the same way KiCad's annotator does it with "sheet number x 100". Power is 1xx, the MCU 2xx, the motor driver 3xx, sensing 4xx and the bus 5xx. The holes on the overview sheet are 6xx, and H605 / H606 are the tooling holes.

Rev. 2A and 2B boards and the notebooks use the older names, where a letter named the job a part does. `Rv1` and `Cv1` were part of the same divider, for example. This table maps the old names to the new ones, in the same order.

|Family|Rev. 2 names|Rev. 3A names|
|---|---|---|
|OPA feedback|Rf1, Rf2|R407, R408|
|OPA gain|Rg1, Rg2|R409, R410|
|OPA input pull-ups|Ri1, Ri2|R411, R412|
|VREF divider|Rd1, Rd2, Cd1|R405, R406, C405|
|Shunt and its net ties|Rs1, NT1, NT2|R414, NT401, NT402|
|Terminal and supply dividers|Rv1 - Rv6, Cv1 - Cv3|R415 - R420, C406 - C408|
|VB bias|Rb1, Rb2, Cb1, Cb2|R403, R404, C403, C404|
|NTC|Rn1, TH1, JP2|R413, TH401, JP401|
|Angle sensor (pot)|Ra1, Ra2, Ca1, Ca2|R401, R402, C401, C402|
|Power input and LDO|U1, Cp1 - Cp4, Dp1, Dp2|U101, C101 - C104, D102, D103|
|Lamps (LEDs and their resistors)|Dl2 - Dl4, Rl2 - Rl4|D101, D201, D202, R101, R201, R202|
|MCU, its supply and debug|U2, Cu1, Cu2, Ru1, JP1|U201, C201, C202, R207, JP201|
|Qwiic I2C|Rq1 - Rq4|R203 - R206|
|H-bridge|U3, Ch1 - Ch5, Rh1|U301, C301 - C305, R301|
|One-wire bus|Rx1, Rx2, Dx1|R501, R502, D501|
|Connectors|J1 - J11|J101, J201, J202, J301, J401, J402, J403, J501, J502, J503, J404|
|Test points|TP1 - TP9|TP401, TP402, TP301, TP302, TP403, TP404, TP405, TP406, TP407|
|Mounting holes|H1 - H4|H601 - H604|

## LEDs

All three are deliberately dim. Each resistor is picked for about 2.5 mcd, which is the level of the Rev. 2B blue `DAT` lamp at 1K. That is a datasheet estimate, mcd per mA scaled down to these small currents, not a measurement. There is no `VSYS` lamp from Rev. 3A on.

|LED|Ref|Color|Meaning|
|---|---|---|---|
|`3V3`|D101|yellow|Logic rail up. R101 5K1, about 0.3 mA.|
|`DAT`|D201|green|Servo bus activity (active low). Passive lamp on the `DATA` line, no firmware involved. R201 27K, about 30 uA while the bus is low. That current flows into whichever node pulls the bus low.|
|`STA`|D202|red|Servo health (`PC7`, active low), never traffic. In precedence order: lit for a 150 ms lamp test at boot, solid while a fault is latched (until the torque ack clears it), a 1 Hz blink while the belt refuses Position (`refused_modes`: the servo needs an identification, whether its images did not load or a loaded set holds a zero Ke, cap or ceiling), dark when healthy. R202 10K, about 0.15 mA.|

## Test points & probing

Nine 1.0 mm probe pads, labeled on silk. Seven sit in two rows between the position header and the sense network; `OPA` sits beside the MCU on the op-amp output, and `VS` beside the LinkE header. They take a scope tip or a pogo pin; nothing clips on, so for hands-free capture solder a wire loop to the pad.

|Silk|Ref|Net|What it is|
|---|---|---|---|
|`GND`|TP401|`GND`|Ground for the two-row group.|
|`OPA`|TP402|`OPA_OUT`|Op-amp output, ADC `A7`. Inline on the trace into `PD4`.|
|`IN1`|TP301|`DRV_IN1`|H-bridge PWM input 1 (`PC6`, TIM1 CH3).|
|`IN2`|TP302|`DRV_IN2`|H-bridge PWM input 2 (`PC5`, TIM1 CH2).|
|`VA`|TP403|`VSNA`|`MOT_A` divider tap, ADC `A0`. On the trace into `PA2`.|
|`VB`|TP404|`VSNB`|`MOT_B` divider tap, ADC `A1`. On the trace into `PA1`. Not the bias node `VB`, which is probed at C404.|
|`VS`|TP405|`VSNS`|`VSYS` divider tap, ADC `A2`.|
|`VP1`|TP406|`VPOS1`|Position channel 1 after its RC filter, ADC `A5`.|
|`VP2`|TP407|`VPOS2_NTC`|Position channel 2 or the NTC divider after its RC filter, ADC `A6`. Follows JP401.|

`OPA` is in the signal path, so the pad adds no stub to that net. `VA`, `VB`, `IN1` and `IN2` sit 1 mm beside a via that their trace runs through. The rest are short spurs off filtered or driven nodes. `VREF` has no pad: probe at `C405`. The kelvin pair `ISNS+` / `ISNS-` has no pad on purpose. The 4x M2 mounting holes (2.2 mm) are tied to `GND` for an alligator clip.

## Power and grounding

Battery (`VBAT`) and LinkE 5 V (`VPROG`) OR into `VSYS` through D102 / D103. The SS54s drop about 0.25 V at rest (the firmware's `rail_drop_mv`, which a host adds back to `VSYS` for the pack voltage), and they block regenerated current from flowing back into either supply. `VSYS` is the raw motor rail and also feeds the LDO. `+3V3` is logic and the DRV8837 VCC.

The bridge decoupling (C301 100nF on the driver's VCC pin, C302 100nF plus C303 / C304 10uF plus C305 100uF on `VSYS`) returns to `GND`, not `PGND`. That is deliberate. At PWM timescales the motor current loops cap to bridge to motor to `PGND` and back to the cap. If those caps landed on the `PGND` side, the loop would close without crossing the shunt and the ADC would only see average draw instead of the real chopped current.

`PGND` is a tiny island on the top layer: the driver's GND pins and thermal pad, R301, NT401, and the `PGND` side of the shunt. Two vias in the thermal pad reach a small patch of it on the back, right under the driver. Nothing else.

## Cost at JLCPCB

This is the JLCPCB quote for 5 boards of Rev. 3A, assembled on the top side, from November 2026.

|Item|Price|
|---|---|
|PCB, 5 pcs (4 layers, 1.6 mm, green, HASL with lead)|$8.00|
|Economic assembly, 5 pcs|$49.63|
|Shipping (estimate)|$11.70|
|Coupon|-$6.00|
|**Total**|**$63.33**|

That is about $12.67 a board at my door, or $11.53 a board before shipping and the coupon.

The assembly price breaks down like this:

|Item|Price|
|---|---|
|Setup fee|$8.24|
|Stencil|$1.55|
|Components (33 BOM lines)|$8.47|
|Extended components fee|$24.72|
|SMT assembly|$1.42|
|Hand-soldering labor|$3.61|
|Manual assembly|$0.71|
|Nitrogen reflow|$0.91|

The extended fee works out to eight parts at $3.09 each. Eight SMD parts are outside the JLCPCB basic library, which are U201, U301, U101, R414, TH401, D501, C305 and J202. I found no basic part for any of them. After this order D501 moved to the H3V3U10B, a JLCPCB preferred part, which Economic assembly fits with no loading fee. The next order has seven. The hand-soldering lines are the three JST connectors (J101, J502, J503).

The pin headers are not in this price. I solder those myself.

The setup, stencil and extended fees are per order and not per board, so a bigger batch costs less per board.

The surface finish decides which assembly service JLCPCB offers:

|Finish|Extra cost|Economic assembly|Logo|
|---|---|---|---|
|HASL with lead|none|yes|tin|
|ENIG|$17.20 per order|yes|gold|
|OSP|none|no, Standard only|bare copper under the coating|

HASL and ENIG both work with Economic assembly, so the finish is your choice. ENIG gives flatter pads and the gold logo. The quote above happens to use HASL with lead, picked for cost.

> **Do not select OSP.** It is free, but it switches the order to Standard assembly, and that about doubles the assembly cost (my estimate, see below).

Standard assembly costs about twice as much on a board like this. It charges a feeder fee for every part type and not only for the extended ones, and its setup and stencil fees are higher. By JLCPCB's fee table that comes to about $97 for these 5 boards, against $49.63. It also wants a board of at least 70 x 70 mm with edge rails and fiducials, and this board is 50 x 40 mm with none.

## Programming

Use a **WCH-LinkE** on J201. The link talks the CH32V006's 1-wire protocol on `SWDIO`.

### First boot

The MCU's `nRST` and the op-amp `+` input share pin `PD7`. Fresh chips come out of the factory with `RST_MODE=10`, so the pin is reset, and the sense network holds it at about 0.8 V, low enough to keep the MCU in reset if it were connected. JP201 breaks the link until the option byte is flipped:

1. Make sure JP201 is open (no solder bridging the pads).
2. Flash the board, then program the USER option bytes over the WCH-LinkE to set `RST_MODE=11` so `PD7` becomes a GPIO.
3. Close JP201 with a small solder blob.

Do not close JP201 early. On an unprovisioned chip the op-amp network holds the pin low and the chip sits in reset. Recovery is reopening the jumper.

After this, the board runs as designed and current sense is live.
