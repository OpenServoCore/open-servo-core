# OSC SG90 V006

> **Schematic and layout done, not fabricated yet.**
> The board uses a standard SOT-23-5 LDO, a 1206 alloy shunt and JLCPCB basic 0402 passives, on 4 layers.
> Numbers and behavior below are design intent, not measured. The sense chain uses the dev board's (osc-dev-v006 Rev. 2B) topology with its own shunt and gain values, and firmware has never run on *this* board. Don't fab this without doing your own review first, and expect changes when bringup happens.

OpenServoCore swap board for SG90 and MG90 class hobby servos. It replaces the factory PCB inside the servo case. CH32V006 based, single-wire TTL servo bus ([osc-native protocol](../../../docs/osc-native-protocol.md)). It reads one position channel (the servo's pot) and an onboard NTC. A second position channel, a motor-side encoder and an external NTC are not on this board.

## Overview

- **MCU** - CH32V006F8U7 (RISC-V, 48 MHz, 62 KB flash, 8 KB RAM, UQFN-20, 105 C grade).
- **Motor driver** - TI DRV8837DSGR (U2). H-bridge with IN1/IN2 PWM, 1.8 A peak, overcurrent trip from 1.9 A, VM up to 11 V. It sits on the back, and its exposed pad sits on a small back-side `PGND` pour that runs straight to the shunt. The pad has no vias, because the inner ground plane is `GND`.
- **Current sense** - 100 mOhm kelvin-connected low-side shunt (R2) feeding the MCU's on-chip op-amp in bare mode. An external four-resistor difference network sets G = 12000 / 1500 = 8. R5 / R8 (1K5) bring the shunt taps into the op-amp inputs, R10 (12K) is the feedback resistor, and R7 (12K) ties the + input to `VREF`, a 2K / 1K divider off `+3V3` (R3 / R4, about 1.09 V). Two pull-ups (R6 / R9, 4K7) lift the op-amp inputs to about 0.82 V. With the divider's source resistance and the pull-ups included, the chain works out to about 0.804 V/A (about 1 mA per count) with zero current at about 1.09 V, so both current directions are visible. The output saturates near +2.56 A and -1.32 A nominal. The network is 1 % parts, so the zero spreads about +/-0.25 V board to board and firmware has to measure it at boot. With every resistor at 1 %, 999 boards of 1000 still read past +2.2 A. That clears an MG90 stall (about 1.7 A on 8.4 V) and the lowest overcurrent trip of the DRV8837, so the range fits the two servos this board is for. A gain of 10 would not: about one board in twenty would stop reading under 1.9 A.
- **LDO** - MaxLinear SPX3819M5-L-3-3 (U1), 500 mA, SOT-23-5, 2.5-16 V input (20 V absolute max), +/-1 % output, with thermal shutdown. `+3V3` is also the ADC reference, which is why the regulator is a 1 % part. EN is tied to `VSYS`, and C2 (10 nF) on the BYP pin lowers the output noise. C2 is optional, leave it out if space is short. C1 (1 uF) is the input capacitor and C3 (10 uF, 0603) the output capacitor. The datasheet asks for 1 to 2.2 uF on the output and only names electrolytic and tantalum parts, so check `+3V3` for ringing on the first board. The LDO runs straight off `VSYS`, so at 8.4 V each milliamp of `+3V3` costs about 5 mW in it, at 191 C/W junction to ambient. The `+3V3` budget is about 35 mA and the board draws about 17 mA.
- **Servo bus** - single-wire half-duplex UART on `PC0`, wired straight to the MCU through a 22 Ohm series resistor (R11). No buffer. D1 (H3V3U10B, 3.3 V, 0.3 pF) clamps the line at the connector, ahead of R11. It is a JLCPCB preferred part, so it carries no loading fee. R12 is a 100K idle keeper to `+3V3` on the MCU side, so `DATA` never floats with no host on the wire. It is too weak to be the bus pull-up, which lives at the host end.
- **Power input** - 2S Li-ion (up to 8.4 V) on the servo cable. There is no bulk capacitor, only about 10 uF of ceramic, so avoid hot-plugging into a stiff 2S supply until bringup has scoped it.
- **Debug** - WCH-LinkE over the CH32V006 1-wire SWDIO, on four pogo pads on the back (J4). An open solder jumper (JP1) can put SWDIO on the servo cable's `DATA` wire instead, to flash through the cable.
- **Position feedback** - potentiometer or a single-output analog sensor on J3, one channel on ADC A5.
- **Supply and terminal sense** - `VSYS` measured through its own divider, plus both motor terminals referenced to a common bias (`VB`) so back-EMF is readable while the bridge coasts.
- **Temperature** - onboard NTC (TH1, 10K, B25/50 3950) under a 10K pull-up (R14), on ADC A1. C10 (100 nF) filters the node.
- **Board** - 13 x 10 mm, 4-layer 1.6 mm FR4 TG135 on JLCPCB's default stackup (JLC04161H-7628), HASL. The passives are on the front. The MCU, driver, LDO, shunt and NTC are on the back, with the motor pads, the debug pads and JP1.

## MCU pinout

CH32V006F8U7, UQFN-20.

|Pin|Port|Net|Function used|
|---|---|---|---|
|1|PD7|`RST`|NRST, on the debug pads (J4 pin 4)|
|2|PA1|`VNTC`|ADC A1, NTC|
|3|PA2|`OPA_P`|Op-amp + input (OPP0)|
|4|VSS|`GND`||
|5|PD0|`OPA_N`|Op-amp - input (OPN1)|
|6|VDD|`+3V3`||
|7|PC0|`DATA`|USART1 TX (Remap3), half-duplex bus|
|8|PC1|-|Not connected|
|9|PC2|-|Not connected|
|10|PC3|`DRV_EN`|DRV8837 nSLEEP, GPIO|
|11|PC4|`VSNA`|ADC A2, terminal A sense|
|12|PC5|`IN1`|TIM1 CH2 (Remap8), DRV8837 IN1|
|13|PC6|`IN2`|TIM1 CH3 (Remap8), DRV8837 IN2|
|14|PC7|-|Not connected|
|15|PD1|`SWDIO`|Debug pads, and onto `DATA` when JP1 is bridged|
|16|PD2|`VSNS`|ADC A3, supply sense|
|17|PD3|`VSNB`|ADC A4, terminal B sense|
|18|PD4|`OPA_OUT`|Op-amp output, ADC A7|
|19|PD5|`VPOS1`|ADC A5, position|
|20|PD6|-|Not connected|
|EP|VSS|`GND`||

`IN1` / `IN2` sit on TIM1 CH2 / CH3 here, the reverse of the dev board. Firmware for this board has to swap `MOTOR_IN1_CH` and `MOTOR_IN2_CH` (in `firmware/servo-ch32/src/cfg/chip.rs`). The analog inputs do not follow the dev board: the NTC is on `A1`, terminal A on `A2`, the supply on `A3`, terminal B on `A4` and position on `A5`, and `DRV_EN` is on PC3. The pins were picked for the layout. `IN2`, `IN1` and `DRV_EN` leave the MCU on the side that faces the driver, and each analog input sits on the side of the MCU its parts are on. Each board's firmware config names its own pins. There is no sg90 firmware config yet.

The op-amp + input is on PA2 (OPP0), where the dev board uses PD7 (OPP1). PD7 is the reset pin until a one-time `RST_MODE` write, and the dev board needs a jumper to keep the amplifier network off it for the first flash. On PA2 this board needs neither. Firmware takes PA2 as the + input (`PositiveInput::PA2`), but the dev board runs on PD7, so the amplifier's timing and offset figures were measured on the other pin.

## Connectors

Everything is a solder pad. There are no through-hole parts.

### Servo cable - J1 (3 wire pads, front and back)

The front and back pads are tied together through via-in-pad, so a second servo can be chained off the back.

|Pin|Net|Notes|
|---|---|---|
|1|`GND`||
|2|`VSYS`|2S Li-ion, up to 8.4 V|
|3|`DATA`|Half-duplex UART, osc-native protocol|

### Motor - J2 (2 pads, back)

One pad at each left corner, where the SG90 motor tabs land.

|Pin|Net|
|---|---|
|1|`MOT_A`|
|2|`MOT_B`|

### Position sensor - J3 (3 wire pads, 1.55 mm pitch, front, over the MCU)

|Pin|Net|Notes|
|---|---|---|
|1|`+3V3`|Pot top rail / sensor supply|
|2|`GND`||
|3|`POS1`|Wiper|

The wiper goes through a 4K7 + 100 nF RC filter (R13 / C9, fc about 340 Hz).

### Debug - J4 (4 pogo pads, 1.27 mm pitch, back)

|Pin|Net|Notes|
|---|---|---|
|1|`VSYS`|Powers the board from the probe, through the LDO|
|2|`GND`||
|3|`SWDIO`|PD1|
|4|`RST`|PD7 / NRST, so the probe can hold the chip in reset|

### Flashing through the cable - JP1 (open solder jumper, back)

JP1 joins `SWDIO` to `DATA` on the MCU side of R11 when it is bridged. It ships open.

- **To flash through the servo cable** - bridge JP1, wire a WCH-LinkE to the cable (SWDIO to `DATA`, GND to `GND`, 5 V to `VSYS`, which is enough for the LDO), flash, and clear the bridge.
- **Before the board goes on a bus** - JP1 must be open. The debug interface stays live on PD1, so with JP1 bridged every bus packet would reach it as if a probe sent it.

## Design intent

These are the targets the board was laid out around. None are measured.

- **Ground split** - `PGND` (driver and motor current) and `GND` meet only at R2. The driver supply caps (C4 - C6) return to `GND`, so the motor loop has to cross the shunt.
- **Current sense** - the shunt taps are kelvin net ties (NT1 / NT2) on the shunt pads, straight into the gain resistors. The front ground pour is kept off the op-amp network, with solid ground on In1 underneath.
- **Voltage sensing** - 6K8 / 1K5 dividers (ratio 0.181) on `VSNS`, `VSNA` and `VSNB`, each with a 100 pF C0G filter. 8.4 V reads 1.52 V at the ADC. The dividers, the filter caps and the `VB` network carry the dev board's Rev. 3A values on purpose. Firmware samples the taps inside a short PWM window, and its timing is measured on the dev board, so the taps here have to settle the same way: 1229 Ohm into 100 pF, 123 ns. The terminal divider bottoms return to `VB` (R15 470 / R16 100, 0.58 V) instead of GND, so a terminal swinging below ground still reads. The 6K8 (C25917) is a JLCPCB preferred part, not a basic one. Economic assembly charges no loading fee for it.
- **Precision parts** - only two parts are picked with care. The shunt is a 1206 metal alloy part (JIERR JER1206F1R100, 1 %, 50 ppm, 1 W); if the 1206 does not fit, the backup is the 0805 Yageo PE0805FRF470R1L (C2935234, 1 %, 100 ppm, 0.5 W), and the LDO is the 1 % SPX3819 because it is the ADC reference. Every other resistor is a 1 % 100 ppm 0402 part from the JLCPCB basic library, or the preferred one for the 6K8. Firmware measures the current zero and `VB` at boot, and motor identification absorbs the fixed gain error of each board. The terminal filter caps are C0G.
- **Motor path** - the motor outputs are pours on the back, between the driver and the motor pads. Both inner planes sit between them and the sense parts on the front.
- **Supply path** - `VSYS` runs from J1 to the driver as a pour on In2, next to the `+3V3` plane.

## Fabrication

- 4-layer, 1.6 mm, FR4 TG135, on JLCPCB's default stackup JLC04161H-7628. HASL finish. This is the cheapest 4-layer order, and the same one the dev board (Rev. 3A) uses.
- 0.1 mm tracks and clearance, 0.3 / 0.45 mm vias, the smallest via at the standard price.
- Vias are tented, with no plugging and no epoxy fill. They may sit in a pad or right beside one. Solder mask cannot cover a via inside a pad, so that via stays an open hole and takes some solder at reflow.
- Copper stays 0.4 mm from the board edge, so the board can go on a V-cut panel.
- No fiducials and no tooling holes. JLCPCB panelizes a board this small itself.
- Parts on both sides. Everything on the front is a JLCPCB basic or preferred part, so Economic assembly of the front charges no loading fee. The back holds the only extended parts: the MCU, driver, LDO, shunt and NTC.
- The board is meant to be ordered with Economic assembly of the front only, and the back soldered by hand. Order the back parts from LCSC with the boards: U1 SPX3819M5-L-3-3 (C9055), U2 DRV8837DSGR (C39159), U3 CH32V006F8U7 (C55112440), R2 JER1206F1R100 (C49164948) and TH1 10K/3950 (C49247682). U2 and U3 have pads underneath, so add a back-side stencil. Double-sided assembly works too, but that is Standard assembly, which charges a feeder loading fee on every BOM line, basic parts included, plus a larger setup fee and stencil. For this board that comes to about $100 more per order than Economic front-only.
- The BOM and placement files come from the kicad-jlcpcb-tools plugin. J1 - J4, JP1, NT1 and NT2 are left out of both. The plugin keeps its own copy of these flags in `jlcpcb/project.db` and writes them back onto the board when it runs, so set them in the plugin, not only in the footprint properties. A part left in the placement file but out of the BOM makes JLCPCB's upload warn that it won't be assembled.
- The design rules live in `osc-sg90-v006.kicad_dru`. They are the dev board's rules, apart from the differences listed at the top of that file.

## Reference designators

References run in one sequence per prefix (R1 - R22, C1 - C15 and so on). They follow the schematic block by block, left to right along each row and then down to the next row. Inside a block they run top to bottom down each column, then on to the column to its right. The blocks in order: power, motor driver, shunt, op-amp network, MCU, bus, position, NTC, VB reference, terminal and supply sense, connectors. They do not match the dev board's references.

## Mechanical fit

Designed to drop into a standard SG90 / MG90 case:

- Motor tabs solder to J2.
- The pot or sensor wires solder to J3.
- The servo cable solders to J1.
- J4 and JP1 are on the back. Reflashing in the case needs one of them reachable, or the board comes out.

Pad positions are still **to be confirmed against a physical case** when the first boards arrive.

## License

Hardware files (schematic, layout, board files in this directory) are licensed under [CERN-OHL-P v2.0](../../../LICENSE-HARDWARE). See the [top-level README](../../../README.md#license) for the full licensing picture.
