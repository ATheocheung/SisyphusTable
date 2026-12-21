# Sisyphus Sand Table: ME 5305 Term Project (Mecha 03)

**Project page (ME 5305 portfolio):** https://atheocheung.github.io/SisyphusTable/

A kinetic sand table: a magnet on a CoreXY gantry under the table drags a steel ball through sand to draw patterns. A custom STM32G431 PCB drives two NEMA17 steppers through TMC2209 drivers. The table has two modes: **Manual** (two knobs set the ball's position) and **Pattern** (CORDIC-generated spiral, rose, spirograph and star patterns, with a speed knob).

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
| Board | Custom PCB **rev 1** with rework (see "Board rev 1 rework" below) |
| MCU | STM32G431RBT6, HSI 16 MHz system clock |
| Stepper drivers | 2× BTT TMC2209 V1.3, standalone STEP/DIR, 1/8 microstep, Vref ≈ 0.69–0.71 V (~0.5 A RMS) |
| Motors | 2× NEMA17 (ANET 42SHDC3025-24B, 0.9 A rated) |
| Motion | CoreXY, GT2 belt, 20-tooth pulleys → **40 steps/mm**, 300 × 300 mm travel |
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

## Build, flash, run

**Toolchain:** STM32CubeIDE 1.18.0, STM32CubeG4 firmware package V1.6.3, GNU Arm toolchain bundled with CubeIDE.

1. Clone the repo and in STM32CubeIDE choose **File → Import → Existing Projects into Workspace** → `firmware/SisyphusTableV1`.
2. **Project → Clean**, then **Build** (should finish with 0 errors).
3. Wire the ST-Link to the SWD header (3V3, SWCLK, GND, SWDIO, RST, SWO). Remove the Nucleo's ST-Link jumpers so it programs the external board.
4. Power the board from the 12 V adapter, then **Run** (or **Debug**) to flash.
5. Optional: view status over UART: `screen /dev/tty.usbmodemXXXX 115200` (exit with Ctrl-A, K, Y).

### Startup and operation
1. Turn on the rocker switch. The table **homes** (moves 20 mm off the switch, finds the Y limit switch and backs off 3 mm, then does the same for X, and sets the origin).
2. **Mode toggle** selects **Manual** (knobs set the ball position) or **Pattern** (draws patterns).
3. Manual mode: **left knob** = X position, **right knob** = Y position.
4. Pattern mode: **button** = next pattern, **right knob** = speed (2500–800 µs per step). A finished pattern moves on to the next.
5. A limit-switch hit while drawing → **FAULT** (motors off). Recover by power-cycling with the rocker switch.

### Key configuration (`Core/Inc/motion.h`)
`STEPS_PER_MM` (40), `TRAVEL_X_MM` / `TRAVEL_Y_MM` (300), `EDGE_MARGIN_MM` (5), `DRAW_STEP_US` / `HOME_STEP_US` (step timing), `SWAP_XY` / `INVERT_X` / `INVERT_Y` (direction calibration).

## Board rev 1 rework (required to reproduce)

| Issue | Rework |
|---|---|
| "3.3V" and "3V3" were separate nets → driver logic supply unpowered | Jumper wires from 3V3 to both driver VDD pins |
| TMC2209 footprint orientation swapped | Modules mounted rotated 180° in female headers |
| J1 barrel-jack footprint had a round drill for an oval pin; the slot cut into the ground plane and shorted 3V3 to GND inside the board | J1 corner cut off the board; panel-mount jack + rocker switch wired to J2 |
| VDDA (pin 29) and VREF+ (pin 28) not connected to 3V3 | Bodge wire from 3V3 to the VDDA/VREF+ decoupling caps (C13 and C16) |
| F1 fuse bypassed by the external power path | **Not fixed:** no inline fuse yet. Planned for rev 2 |

## Course documents
Lab 9 (firmware architecture and driver planning) and Lab 10 (first power-on and integration) results are summarized on the [portfolio page](https://atheocheung.github.io/SisyphusTable/).
