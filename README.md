# Sisyphus Sand Table: ME 5305 Term Project (Mecha 03)

Project page (ME 5305 portfolio): https://atheocheung.github.io/SisyphusTable/

A kinetic sand table: a magnet on a CoreXY gantry under the table drags a steel ball through sand to draw patterns. A custom STM32G431 PCB drives two NEMA17 steppers through TMC2209 drivers. The table has two modes: Manual (two knobs set the ball's position) and Pattern (CORDIC-generated spiral, rose, spirograph and star patterns, with a speed knob).

Team: Aiden Theocheung, Ellie Hintzman, Parthiv Keshav

---

## Repository layout

| Path | Contents |
|---|---|
| `firmware/SisyphusTableV1/` | STM32CubeIDE project (CubeMX `.ioc`, `Core/`, `Drivers/`, linker script) |
| `firmware/SisyphusTableV1/Core/Src/main.c` | Application FSM, user inputs, status printout |
| `firmware/SisyphusTableV1/Core/Src/motion.c` | CoreXY kinematics, Bresenham stepping, homing, CORDIC pattern engine |
| `firmware/SisyphusTableV1/Core/Src/pot.c` | Potentiometer ADC driver |
| `hardware/pcb/` | Rev 1 (as built): schematics `schematic_mcu.pdf`, `schematic_power.pdf`, `schematic_motor_drivers.pdf`; `pcb_layout.pdf`; Gerbers (zip); `BOM`; Fusion/EAGLE board files |
| `hardware/cad/` | Mechanical CAD exports (STEP) |
| `docs/` | Source of the GitHub Pages portfolio |

## Hardware tested

| Item | Part / setting |
|---|---|
| Board | Custom PCB rev 1 with rework (see "Board rev 1 rework" below) |
| MCU | STM32G431RBT6, HSI 16 MHz system clock |
| Stepper drivers | 2× BTT TMC2209 V1.3, standalone STEP/DIR, 1/8 microstep, Vref ≈ 0.69–0.71 V (~0.5 A RMS) |
| Motors | 2× NEMA17 (ANET 42SHDC3025-24B, 0.9 A rated) |
| Motion | CoreXY, GT2 belt, 20-tooth pulleys → 40 steps/mm, 300 × 300 mm travel |
| Power | 12 V / 5 A adapter (CUI SDI65-12-UD, center-positive), panel jack + rocker switch |
| Programmer | ST-Link from a Nucleo board, wired to the PCB's 6-pin SWD header (U4) |

### Pin map

| Signal | Pin | Notes |
|---|---|---|
| STEP_A / STEP_B | PA5 / PA6 | GPIO outputs (bit-banged step pulses) |
| DIR_A / DIR_B | PC0 / PC1 | |
| EN | PC2 | Active low, boots HIGH (motors off) |
| LIMIT_X / LIMIT_Y | PC9 / PA8 | Pull-up, pressed = 0 |
| SW_MODE | PA0 | Mode toggle: Manual / Pattern |
| BTN_PATTERN | PC7 | Pull-up, pressed = 0 |
| POT_X / POT_Y | PA1 (ADC1_IN2) / PB14 (ADC1_IN5) | |
| USART2 TX / RX | PA2 / PA3 | 115200 8N1 debug output |
| Heartbeat LED | PA4 | |

### Wiring (what plugs into each board header)

Header names and pin labels are as printed on the rev 1 silkscreen.

| Header | Connects to | Pins (silkscreen) | Notes |
|---|---|---|---|
| J2 | Front-panel rocker switch + panel barrel jack | 12 V in | The on-board jack J1 is cut off (see rework below) |
| JP7 | Motor A (via driver U2) | 2B, 1B, 2A, 1A | Coil pairs: 1A/1B and 2A/2B. If a motor runs backward, flip one coil pair |
| JP8 | Motor B (via driver U3) | 2B, 1B, 2A, 1A | Same as JP7 |
| JP3 | X potentiometer (left knob) | GND, POT X, 3V3 | Wiper to POT X |
| JP4 | Y potentiometer (right knob, also speed) | GND, POT Y, 3V3 | Wiper to POT Y |
| JP6 | X limit switch | LIMIT X, GND | Switch NO to LIMIT X, COM to GND (internal pull-up, pressed = 0) |
| JP5 | Y limit switch | LIMIT Y, GND | Same as JP6 |
| JP2 | Pattern button | PATTERN, GND | Momentary, to GND |
| JP1 | Manual/Pattern toggle | GND, MODE | Open (high) = Pattern, closed to GND (low) = Manual |
| U4 | ST-Link (SWD) | SWO, RST, SWDIO, GND, SWCLK, 3V3 | Matches the Nucleo's CN4 SWD header |
| JP9 | ST-Link virtual COM port (UART debug log) | USART TX, USART RX | USART2 (PA2/PA3), 115200 baud. Board TX → ST-Link RX, board RX → ST-Link TX (on a Nucleo, the ST-Link's VCP pins are on CN3) |

<!-- TODO: check this table against the real table: which physical motor is A, and whether any wire swaps (e.g. the limit switches) need noting -->

## Build, flash, run

Toolchain: STM32CubeIDE 1.18.0, STM32CubeG4 firmware package V1.6.3, GNU Arm toolchain bundled with CubeIDE.

1. Clone the repo and in STM32CubeIDE choose File → Import → Existing Projects into Workspace → `firmware/SisyphusTableV1`.
2. Project → Clean, then Build (should finish with 0 errors).
3. Wire the ST-Link to the SWD header (3V3, SWCLK, GND, SWDIO, RST, SWO). Remove the Nucleo's ST-Link jumpers so it programs the external board.
4. Power the board from the 12 V adapter, then Run (or Debug) to flash.
5. Optional: view status over UART: `screen /dev/tty.usbmodemXXXX 115200` (exit with Ctrl-A, K, Y).

### Startup and operation
1. Turn on the rocker switch. The table homes (moves 20 mm off the switch, finds the Y limit switch and backs off 3 mm, then does the same for X, and sets the origin).
2. Mode toggle selects Manual (knobs set the ball position) or Pattern (draws patterns).
3. Manual mode: left knob = X position, right knob = Y position.
4. Pattern mode: button = next pattern, right knob = speed (2500–800 µs per step). A finished pattern moves on to the next.
5. A limit-switch hit while drawing → FAULT (motors off). Recover by power-cycling with the rocker switch.

### Key configuration (`Core/Inc/motion.h`)
`STEPS_PER_MM` (40), `TRAVEL_X_MM` / `TRAVEL_Y_MM` (300), `EDGE_MARGIN_MM` (5), `DRAW_STEP_US` / `HOME_STEP_US` (step timing), `SWAP_XY` / `INVERT_X` / `INVERT_Y` (direction calibration).

## Board rev 1 rework (required to reproduce)

| Issue | Rework |
|---|---|
| "3.3V" and "3V3" were separate nets → driver logic supply unpowered | Jumper wires from 3V3 to both driver VDD pins |
| TMC2209 footprint orientation swapped | Modules mounted rotated 180° in female headers |
| J1 barrel-jack footprint had a round drill for an oval pin; the slot cut into the ground plane and shorted 3V3 to GND inside the board | J1 corner cut off the board; panel-mount jack + rocker switch wired to J2 |
| VDDA (pin 29) and VREF+ (pin 28) not connected to 3V3 | Bodge wire from 3V3 to the VDDA/VREF+ decoupling caps (C13 and C16) |
| F1 fuse bypassed by the external power path | Not fixed: no inline fuse yet. Planned for rev 2 |

## Course documents
Lab 9 (firmware architecture and driver planning) and Lab 10 (first power-on and integration) results are summarized on the [portfolio page](https://atheocheung.github.io/SisyphusTable/).
