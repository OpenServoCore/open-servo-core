# OSC SG90 V006 - Rev. 1A

> **Rev. 1A: schematic and layout done, not fabricated yet.**
> The board uses a 1 x 1 mm DFN LDO, an 0805 alloy shunt and JLCPCB basic 0402 passives, on 4 layers.
> Numbers and behavior below are design intent, not measured. The sense chain uses the dev board's (osc-dev-v006 Rev. 2B) topology with its own shunt and gain values, and firmware has never run on *this* board. Don't fab this without doing your own review first, and expect changes when bringup happens.

OpenServoCore swap board for SG90 and MG90 class hobby servos. It replaces the factory PCB inside the servo case. CH32V006 based, single-wire TTL servo bus ([osc-native protocol](../../../docs/osc-native-protocol.md)). It reads one position channel (the servo's pot) and an onboard NTC. A second position channel, a motor-side encoder and an external NTC are not on this board.

![Front](docs/front.webp)

![Back](docs/back.webp)

KiCad renders of Rev. 1A, front and back.

## Overview

- **MCU** - CH32V006F8U7 (RISC-V, 48 MHz, 62 KB flash, 8 KB RAM, UQFN-20, 105 C grade).
- **Motor driver** - TI DRV8837DSGR (U2). H-bridge with IN1/IN2 PWM, 1.8 A peak, overcurrent trip from 1.9 A, VM up to 11 V. Its exposed pad sits on a small `PGND` pour that runs straight to the shunt. Two vias in the pad tie it to a second `PGND` pour on the back, to spread the heat of a long stall. They stop at the outer layers, because the inner ground plane is `GND`.
- **Current sense** - 100 mOhm kelvin-connected low-side shunt (R2) feeding the MCU's on-chip op-amp in bare mode. An external four-resistor difference network sets G = 12000 / 1500 = 8. R5 / R8 (1K5) bring the shunt taps into the op-amp inputs, R10 (12K) is the feedback resistor, and R7 (12K) ties the + input to `VREF`, a 2K / 1K divider off `+3V3` (R3 / R4, about 1.09 V). Two pull-ups (R6 / R9, 4K7) lift the op-amp inputs to about 0.82 V. With the divider's source resistance and the pull-ups included, the chain works out to about 0.804 V/A (about 1 mA per count) with zero current at about 1.09 V, so both current directions are visible. The output saturates near +2.56 A and -1.32 A nominal. The network is 1 % parts, so the zero spreads about +/-0.25 V board to board and firmware has to measure it at boot. With every resistor at 1 %, 999 boards of 1000 still read past +2.2 A. That clears an MG90 stall (about 1.7 A on 8.4 V) and the lowest overcurrent trip of the DRV8837, so the range fits the two servos this board is for. A gain of 10 would not: about one board in twenty would stop reading under 1.9 A.
- **LDO** - PJSEMI PJ54M33DE (U1), 350 mA, DFN1x1-4L (1 x 1 mm), 3-45 V input (55 V absolute max), +/-2 % output at 25 C, with current limit and thermal shutdown. It is picked for size over accuracy. `+3V3` is also the ADC reference, so the 2 % is a fixed scale error on every ADC reading of the board, and `+3V3` should be measured on each board at bringup. EN has no internal pull, so it is tied to `VSYS`. The package's centre pad is not in the pin table, so it is soldered but left unconnected. C1 (1 uF) is the input capacitor. C2 and C3 (10 uF each, 0402, 6.3 V) are the output capacitors. The datasheet asks for at least 10 uF on the output, and one 6.3 V 0402 part keeps only about 4 uF of that at 3.3 V, so there are two. Still check `+3V3` for ringing on the first board. The LDO runs straight off `VSYS`, so at 8.4 V each milliamp of `+3V3` costs about 5 mW in it, at 250 C/W junction to ambient. The board draws about 17 mA, about 22 C of rise.
- **Servo bus** - single-wire half-duplex UART on `PC0`, wired straight to the MCU through a 22 Ohm series resistor (R11). No buffer. D1 (H3V3U10B, 3.3 V, 0.3 pF) clamps the line at the connector, ahead of R11. It is a JLCPCB preferred part, so it carries no loading fee. R12 is a 100K idle keeper to `+3V3` on the MCU side, so `DATA` never floats with no host on the wire. It is too weak to be the bus pull-up, which lives at the host end.
- **Power input** - 2S Li-ion (up to 8.4 V) on the servo cable. There is no bulk capacitor, only about 10 uF of ceramic, so avoid hot-plugging into a stiff 2S supply until bringup has scoped it.
- **Debug** - WCH-LinkE over the CH32V006 1-wire SWDIO, on four pogo pads on the back (J4). An open solder jumper (JP1) can put SWDIO on the servo cable's `DATA` wire instead, to flash through the cable.
- **Position feedback** - potentiometer or a single-output analog sensor on J3, one channel on ADC A5.
- **Supply and terminal sense** - `VSYS` measured through its own divider, plus both motor terminals referenced to a common bias (`VB`) so back-EMF is readable while the bridge coasts.
- **Temperature** - onboard NTC (TH1, 10K, B25/50 3950) under a 10K pull-up (R14), on ADC A6. C10 (100 nF) filters the node.
- **Board** - 13 x 10 mm, 4-layer 1.6 mm FR4 TG135 on JLCPCB's default stackup (JLC04161H-7628), HASL. Every part is on the front. Only the position sensor pads (J3) and the debug pads (J4) are on the back. The back silkscreen reads "SG90 V006 Rev 1A".

## MCU pinout

CH32V006F8U7, UQFN-20.

|Pin|Port|Net|Function used|
|---|---|---|---|
|1|PD7|`RST`|NRST, on the debug pads (J4 pin 4). PA4 is bonded to the same pin in this package, so PA4 must stay an input.|
|2|PA1|`OPA_N`|Op-amp - input (OPN0)|
|3|PA2|`VSNS`|ADC A0, supply sense|
|4|VSS|`GND`||
|5|PD0|-|Not connected|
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
|16|PD2|`VSNB`|ADC A3, terminal B sense|
|17|PD3|`OPA_P`|Op-amp + input (OPP2)|
|18|PD4|`OPA_OUT`|Op-amp output, ADC A7|
|19|PD5|`VPOS1`|ADC A5, position|
|20|PD6|`VNTC`|ADC A6, NTC|
|EP|VSS|`GND`||

`IN1` / `IN2` sit on TIM1 CH2 / CH3 here, the reverse of the dev board. Firmware for this board has to swap `MOTOR_IN1_CH` and `MOTOR_IN2_CH` (in `firmware/servo-ch32/src/cfg/chip.rs`). The analog inputs do not follow the dev board: the supply is on `A0`, terminal A on `A2`, terminal B on `A3`, position on `A5` and the NTC on `A6`, and `DRV_EN` is on PC3. The pins were picked for the layout. `IN2`, `IN1` and `DRV_EN` leave the MCU on the side that faces the driver. The op-amp + input and terminal B sit on the bottom edge next to their parts, and the NTC is on the corner pin nearest TH1. The op-amp - input can only be PA1 or PD0, both on the right edge, so it takes PA1, the one nearer the network. Each board's firmware config names its own pins. There is no sg90 firmware config yet.

The op-amp inputs are PD3 (OPP2) and PA1 (OPN0). The dev board uses PD7 (OPP1) and PD0 (OPN1). PD7 is the reset pin until a one-time `RST_MODE` write, and the dev board needs a jumper to keep the amplifier network off it for the first flash. On PD3 this board needs neither. Firmware takes PD3 and PA1 as the inputs (`PositiveInput::PD3`, `NegativeInput::PA1`), but the dev board runs on PD7 and PD0, so the amplifier's timing and offset figures were measured on other pins.

## Connectors

Everything is a solder pad. There are no through-hole parts. Every connector pad has a short silkscreen label next to it, so the wires can go on without the README. J1 and J2 are labeled on both sides.

|Silk|Meaning|
|---|---|
|`G`|`GND`|
|`V`|`VSYS`|
|`D`|`DATA` (J1)|
|`SW`|`SWDIO` (J4)|
|`R`|`RST` (J4)|
|`+`|`+3V3` (J3)|
|`P`|`POS1` (J3)|
|`A` / `B`|`MOT_A` / `MOT_B` (J2)|
|`SWD`|JP1, the jumper that puts `SWDIO` on `DATA`|

### Servo cable - J1 (3 plated through-hole pads, 2.0 mm pitch, right edge)

The pads are plated through, so the cable can be soldered from either side, and a second servo can be chained off the back.

|Pin|Net|Notes|
|---|---|---|
|1|`GND`||
|2|`VSYS`|2S Li-ion, up to 8.4 V|
|3|`DATA`|Half-duplex UART, osc-native protocol|

### Motor - J2 (2 plated through-hole pads, 2.0 mm pitch, left edge)

Both pads sit on the left edge, where the SG90 motor tabs land.

|Pin|Net|
|---|---|
|1|`MOT_A`|
|2|`MOT_B`|

### Position sensor - J3 (3 wire pads, 1.55 mm pitch, back, under the MCU)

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

### Flashing through the cable - JP1 (open solder jumper, front)

JP1 joins `SWDIO` to `DATA` on the MCU side of R11 when it is bridged. It ships open.

- **To flash through the servo cable** - bridge JP1, wire a WCH-LinkE to the cable (SWDIO to `DATA`, GND to `GND`, 5 V to `VSYS`, which is enough for the LDO), flash, and clear the bridge.
- **Before the board goes on a bus** - JP1 must be open. The debug interface stays live on PD1, so with JP1 bridged every bus packet would reach it as if a probe sent it.

## Design intent

These are the targets the board was laid out around. None are measured.

- **Ground split** - `PGND` (driver and motor current) and `GND` meet only at R2. The driver supply caps (C4 - C6) return to `GND`, so the motor loop has to cross the shunt.
- **Current sense** - the shunt taps are kelvin net ties (NT1 / NT2) on the shunt pads, straight into the gain resistors. The front ground pour is kept off the op-amp network, with solid ground on In1 underneath.
- **Voltage sensing** - 6K8 / 1K5 dividers (ratio 0.181) on `VSNS`, `VSNA` and `VSNB`, each with a 100 pF C0G filter. 8.4 V reads 1.52 V at the ADC. The dividers, the filter caps and the `VB` network carry the dev board's Rev. 3A values on purpose. Firmware samples the taps inside a short PWM window, and its timing is measured on the dev board, so the taps here have to settle the same way: 1229 Ohm into 100 pF, 123 ns. The terminal divider bottoms return to `VB` (R15 470 / R16 100, 0.58 V) instead of GND, so a terminal swinging below ground still reads. The 6K8 (C25917) is a JLCPCB preferred part, not a basic one. Economic assembly charges no loading fee for it.
- **Precision parts** - only the shunt is picked with care. It is an 0805 metal alloy part (Yageo PE0805FRF470R1L, 1 %, 100 ppm, 0.5 W). An MG90 stall puts about 0.29 W in it. Every other resistor is a 1 % 100 ppm 0402 part from the JLCPCB basic library, or the preferred one for the 6K8. Firmware measures the current zero and `VB` at boot, and motor identification absorbs the fixed gain error of each board. The terminal filter caps are C0G.
- **Motor path** - the motor outputs are short pours on the front, from the driver straight to J2 on the left edge. They stay clear of the op-amp network along the bottom edge, with solid ground on In1 under both.
- **Supply path** - `VSYS` runs from J1 to the driver as a pour on In2, next to the `+3V3` plane.

## Fabrication

- 4-layer, 1.6 mm, FR4 TG135, on JLCPCB's default stackup JLC04161H-7628. HASL finish. This is the cheapest 4-layer order, and the same one the dev board (Rev. 3A) uses.
- 0.1 mm tracks and clearance, 0.3 / 0.45 mm vias, the smallest via at the standard price.
- Vias are tented, with no plugging and no epoxy fill. They may sit in a pad or right beside one. Solder mask cannot cover a via inside a pad, so that via stays an open hole and takes some solder at reflow.
- Copper stays 0.2 mm from the board edge, JLCPCB's minimum for a routed edge. Order single boards or a mouse-bite panel. A V-cut panel needs 0.4 mm, so it won't work.
- No fiducials and no tooling holes. JLCPCB panelizes a board this small itself.
- Every assembled part is on the front, so one Economic assembly order builds the whole board. Only the pot pads (J3) and the debug pads (J4) are on the back, and neither takes a part. Double-sided assembly would be Standard assembly, which charges a feeder loading fee on every BOM line, basic parts included. For this board that comes to about $100 more per order.
- Five parts are JLCPCB extended parts and each one costs a loading fee: U1 PJ54M33DE (C22470321), U2 DRV8837DSGR (C39159), U3 CH32V006F8U7 (C55112440), R2 PE0805FRF470R1L (C2935234) and TH1 10K/3950 (C49247682). D1 and the 6K8 resistors also show as extended, but they are preferred parts, so they cost nothing extra. See [Ordering options](#ordering-options) for what the five add, and for soldering them by hand.
- The BOM and placement files come from the kicad-jlcpcb-tools plugin. J1 - J4, JP1, NT1 and NT2 are left out of both. These are the "exclude from BOM" and "exclude from position files" flags, and the schematic is where they live. Update PCB from Schematic copies them onto the footprints, and the plugin reads them from the board every time it starts, so a flag set only on the board is lost at the next update. A part left in the placement file but out of the BOM makes JLCPCB's upload warn that it won't be assembled.
- U1 uses its own footprint, `PJSEMI_DFN1x1-4L_Tight`. The copper is the TI X2SON-4 land, but it is turned so pin 1 (VOUT) sits bottom left at 0 degrees. That is how the PJSEMI datasheet draws the part from the top (its package drawing is a bottom view), and it is also how JLCPCB's part model is drawn. So U1 goes into the placement file at 0 degrees and needs no rotation correction in the plugin. On the stock X2SON footprint JLCPCB's preview puts pin 1 on the wrong corner. After uploading, check that JLCPCB's pin 1 dot lands on U1's bottom left corner, next to C3.
- The design rules live in `osc-sg90-v006.kicad_dru`. They are the dev board's rules, apart from the differences listed at the top of that file.

### Ordering options

There are three ways to order this board. The prices below are JLCPCB quotes for 5 boards, plus 10 boards for full assembly. Prices move, so treat them as a rough guide.

#### 1. Full JLCPCB assembly - $41.61 for 5, $47.22 for 10

JLCPCB builds the whole board and it arrives ready to flash. This is the easiest way, and for most people the best one.

|Item|5 boards|10 boards|
|---|---|---|
|PCB|$8.00|$8.00|
|Assembly setup fee|$8.24|$8.24|
|Stencil|$1.55|$1.55|
|Components (22 lines)|$6.33|$10.92|
|Extended components fee|$15.45|$15.45|
|SMT assembly|$1.13|$2.07|
|Nitrogen reflow|$0.91|$0.99|
|**Total**|**$41.61**|**$47.22**|
|Per board|$8.32|$4.72|

![JLCPCB quote with every part assembled, 5 boards](docs/jlcpcb-quote-all-parts.webp)

![JLCPCB quote with every part assembled, 10 boards](docs/jlcpcb-quote-all-parts-10.webp)

The extended components fee is the loading fee for the five extended parts (U1, U2, U3, R2 and TH1), about $3.09 each.

Most of the price is fixed fees: the PCB, the setup fee, the stencil and the extended part loading fees come to about $33 no matter how many boards you order. Each board past the fifth only adds about $1.12, almost all of it parts. So 10 boards cost only $5.61 more than 5, and the spares come in handy at bringup.

#### 2. Partial JLCPCB assembly - $20.98

JLCPCB assembles everything except the five extended parts, and you solder those yourself. Untick U1, U2, U3, R2 and TH1 in JLCPCB's parts list before ordering.

|Item|Price|
|---|---|
|PCB|$8.00|
|Assembly setup fee|$8.24|
|Stencil|$1.55|
|Components (17 lines)|$1.58|
|SMT assembly|$0.70|
|Nitrogen reflow|$0.91|
|**Total**|**$20.98**|

![JLCPCB parts list with the five extended parts left out](docs/jlcpcb-bom-hand-solder-5.webp)

![JLCPCB quote with the five extended parts left out](docs/jlcpcb-quote-hand-solder-5.webp)

This only makes sense if you already have the five parts around. Otherwise go with option 1. Buying them from LCSC costs about $4.75 for 5 boards, and with shipping on top you end up paying about the same as the loading fees you saved.

The five are not equally easy by hand. R2 (0805) and TH1 (0402) are simple. U2 (WSON-8) and U3 (UQFN-20) have pads underneath at fine pitch and need solder paste and hot air. U1 is a 1 x 1 mm DFN at 0.625 mm pitch, the hardest of the five to place.

#### 3. Board only - $8.00

Order the bare PCB and solder every part yourself. This is for when you have the parts around and want the minimal order, or when you just enjoy soldering. The passives are 0402 apart from C6 (0603) and R2 (0805). U1, U2 and U3 need paste and hot air, so a stencil helps.

## Reference designators

References run in one sequence per prefix (R1 - R22, C1 - C15 and so on). They follow the schematic block by block, left to right along each row and then down to the next row. Inside a block they run top to bottom down each column, then on to the column to its right. The blocks in order: power, motor driver, shunt, op-amp network, MCU, bus, position, NTC, VB reference, terminal and supply sense, connectors. They do not match the dev board's references.

## Mechanical fit

Designed to drop into a standard SG90 / MG90 case:

- Motor tabs solder to J2.
- The pot or sensor wires solder to J3.
- The servo cable solders to J1.
- J4 is on the back and JP1 is on the front. Reflashing in the case needs one of them reachable, or the board comes out.

Pad positions are still **to be confirmed against a physical case** when the first boards arrive.

## License

Hardware files (schematic, layout, board files in this directory) are licensed under [CERN-OHL-P v2.0](../../../LICENSE-HARDWARE). See the [top-level README](../../../README.md#license) for the full licensing picture.
