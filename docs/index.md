---
layout: default
title: Sisyphus Sand Table
---

# Sisyphus Sand Table: ME 5305 Term Project

**Mecha 03:** Aiden Theocheung · Ellie Hintzman · Parthiv Keshav

**Code and design files:** [github.com/Atheocheung/SisyphusTable](https://github.com/Atheocheung/SisyphusTable)

![The finished table: sand tray on top, controls on the front panel](assets/img/table_front.jpg)

## Contents
1. [Why a sand table](#why-a-sand-table)
2. [What it does](#what-it-does)
3. [System design](#system-design)
4. [How it draws](#how-it-draws)
5. [Firmware: the state machine](#firmware-the-state-machine)
6. [Electronics and PCB](#electronics-and-pcb)
7. [Mechanical design](#mechanical-design)
8. [Bill of materials](#bill-of-materials)
9. [Validation and evidence](#validation-and-evidence)
10. [Demonstration videos](#demonstration-videos)
11. [Limitations and what we'd do differently](#limitations-and-what-wed-do-differently)

---

## Why a sand table

<!-- Aiden: this section is in your own words, lightly edited. Change anything that doesn't sound like you. -->

I picked a sand table because I enjoy working with magnets and have always liked zen gardens, and the patterns in the sand tables I'd watched on YouTube were mesmerizing. This class is centered on designing a PCB, so I also wanted a project whose mechanical side would be solid and predictable, leaving room to focus on the electronics.

The best part was doing the full stack in one semester: the mechanical design of the CoreXY gantry, the electrical design, laying out our own board and having it made by JLCPCB, and writing the firmware, all working together in time for demo day.

## What it does

A magnet on a gantry hidden under the table drags a steel ball through a layer of sand, leaving a trail. The table has two modes, selected by a toggle switch on the front panel:

- **Manual mode:** two knobs set the ball's X and Y position directly, so you can draw by hand.
- **Pattern mode:** the table draws mathematical patterns (spiral, 5-petal rose, spirograph, 8-point star). A button cycles through them, and the right knob sets the drawing speed. When a pattern finishes, the table moves on to the next one.

The table homes itself at power-up using two limit switches, so it always knows where the ball is.

![Front panel](assets/img/front_panel.jpg)

*Front panel. Left knob: X position. Right knob: Y position in Manual mode, drawing speed in Pattern mode. Center: power rocker (also the emergency stop), Manual/Pattern toggle and pattern button.*

## System design

![System block diagram](assets/diagrams/system_block.svg)

The design splits into three subsystems that have to agree:

- **Electronics:** a custom STM32G431 PCB with two TMC2209 stepper drivers, powered from a 12 V adapter through a panel jack and a rocker switch that serves as the emergency stop.
- **Firmware:** a state machine that homes the table, reads the user inputs, generates patterns with the MCU's hardware CORDIC unit, and turns every move into synchronized step pulses for both motors.
- **Mechanical:** a CoreXY gantry on 8 mm rods. Two belts move one carriage that carries the magnet. The sand sits in a 430 × 430 mm tray on top.

### Key design choice: CoreXY

In a CoreXY gantry, both motors stay fixed in the corners and two crossing belts move the carriage. Neither motor rides on a moving axis, so the moving mass is small and no motor cables move. The trade-off is that each motor moves *both* axes, so the firmware has to mix them:

```
Motor A = ΔX + ΔY        Motor B = ΔX − ΔY
```

Pure X motion turns both motors the same direction; pure Y motion turns them in opposite directions. The two belts also have to be equally tensioned, or the gantry skews out of square.

## How it draws

Every curve is drawn as a chain of short straight segments, about 2 mm long. In Pattern mode, each pass of the main loop draws one segment:

![Drawing pipeline](assets/diagrams/drawing_pipeline.svg)

### 1. Patterns in polar form

Each pattern is a radius as a function of angle, centered on the table (maximum radius 145 mm):

| Pattern | Equation | Points |
|---|---|---|
| Spiral | r = p·θ / 2π, pitch p = 6.5 mm | θ steps so segments stay ~2 mm |
| Rose | r = R·\|cos 5θ\| | 720 |
| Spirograph | sum of two rotating vectors: 0.62R at angle t, plus 0.37R at angle −1.4t | 1400 (5 turns) |
| Star | r = R·(0.64 + 0.35·cos 8θ) | 800 |

The button cycles spiral → rose → spirograph → star. An optional auto-erase (a tight 4.5 mm-pitch spiral before each pattern) is in the code but turned off with `Motion_SetAutoErase(false)`, because it takes about 10 minutes.

### 2. Hardware CORDIC: polar to Cartesian

The STM32G4 has a CORDIC co-processor that computes trigonometric functions in hardware. Given an angle and a radius, it returns r·cos θ and r·sin θ, which is exactly the polar → (x, y) conversion, in a few clock cycles and without loading the CPU. Inputs are fixed-point q1.31, so the angle is scaled to −π…π → −1…1 and the radius is kept just below 1.0:

```c
void Motion_PolarToXY(float theta_rad, float r_norm, float max_r_mm, float *x_mm, float *y_mm)
{
    float angle_norm = wrap_pi(theta_rad) / PI_F;           /* -pi..pi -> -1..1 */
    if (r_norm >= 1.0f) r_norm = 0.9999999f;                /* q1.31 can't hold 1.0 */

    int32_t in_buf[2]  = { (int32_t)(angle_norm * Q31_SCALE), (int32_t)(r_norm * Q31_SCALE) };
    int32_t out_buf[2] = {0};
    HAL_CORDIC_CalculateZO(&hcordic, in_buf, out_buf, 1, 0);  /* -> r*cos, r*sin */

    *x_mm = ((float)out_buf[0] / Q31_SCALE) * max_r_mm;
    *y_mm = ((float)out_buf[1] / Q31_SCALE) * max_r_mm;
}
```

### 3–5. Straight lines with CoreXY and Bresenham

`Motion_MoveTo()` clamps the target to the safe area (5 mm from each end of travel) and converts millimeters to steps (40 steps/mm: 1/8 microstepping, 20-tooth GT2 pulley). `move_steps()` then mixes the move into motor A and B steps and runs Bresenham's algorithm: the motor with more steps steps on every tick, and the other steps proportionally, spread evenly by an error accumulator. Both motors finish at the same moment, so the path is a straight line. For example, 40 steps on A and 10 on B means B steps on every 4th tick.

```c
int32_t a = cx + cy;                      /* CoreXY mixing */
int32_t b = cx - cy;
/* ... set DIR pins from the signs of a and b ... */
uint32_t n = (na > nb) ? na : nb;         /* ticks = larger step count */
for (uint32_t i = 0; i < n; i++) {
    /* limit-switch checks every tick */
    ea += na; if (ea >= n) { ea -= n; sa = true; }   /* Bresenham */
    eb += nb; if (eb >= n) { eb -= n; sb = true; }
    /* 2 us STEP pulse on the motors that step, then wait step_us */
}
```

Step timing uses the Cortex-M4 DWT cycle counter for microsecond delays. The wait between ticks (`step_us`) is what the speed knob sets in Pattern mode: 2500 µs (about 10 mm/s) to 800 µs (about 31 mm/s). Manual mode always uses 1000 µs (about 25 mm/s).

**Blocking vs. non-blocking:** each 2 mm segment is stepped out in a blocking loop (about 80 ms at 25 mm/s), but the pattern generator itself is non-blocking. It only commits to one segment at a time, so the state machine checks the mode switch, button and speed knob between segments. An earlier version drew a whole spiral in one call and ignored every input for minutes.

## Firmware: the state machine

![Application FSM](assets/diagrams/fsm.svg)

| State | What it does |
|---|---|
| **INIT** | Calibrates the ADC, starts with the drivers disabled (EN high) |
| **HOMING** | Moves 20 mm along X so the carriage is off the switch, drives toward the Y limit switch until it clicks, backs off 3 mm, then does the same for X. Sets the origin. (In the code, the axis called X is the physical Y axis, and vice versa.) |
| **READY** | Motors holding position; reads the mode toggle |
| **MANUAL** | Knob position → target position. The carriage chases the target in ≤ 2 mm chunks with a 1 mm deadband, so it stays responsive and ignores ADC noise |
| **PATTERN** | One pattern segment per loop pass. Button = next pattern; right knob = step interval (speed); a finished pattern moves on to the next |
| **FAULT** | Motors disabled. Entered if homing fails or a limit switch is hit while drawing. Exit by power-cycling |

The FSM is a `switch` statement in the main loop. Because every state does a small amount of work and returns, inputs are checked continuously:

```c
case ST_PATTERN:
    if (!pattern_selected()) { set_state(ST_READY); break; }
    if (button_pressed())   { current_pat = next_pattern(current_pat);
                              Motion_PatternStart(current_pat); }
    speed_us = pattern_speed_us();                       /* right knob -> 2500..800 us */
    mst = Motion_PatternStep(speed_us, &done);
    if (done) { current_pat = next_pattern(current_pat);
                Motion_PatternStart(current_pat); }
    break;
```

The pattern button is debounced in software (50 ms) by polling, and the potentiometers are averaged over 8 ADC samples.

## Electronics and PCB

<video src="assets/video/pcb_3d.mp4" controls muted loop width="640"></video>

*Rev 1 board in Fusion: top side with the STM32 (center), the two TMC2209 driver footprints (red and dark rectangles) and the power section (bottom right), then the bottom side.*

![Rev 1 board layout: red = top copper, blue = bottom copper](assets/img/pcb_layout.png)

*Board layout (red = top copper, blue = bottom). Power enters at the top left (J1, F1, Q1); the 3V3 buck (U1) is at the top; the MCU (U5) sits on the right next to the SWD header (U4) and the input headers; the drivers (U2, U3) are bottom left.*

**Schematics** (three sheets, one per team member; click to open the PDF):

<table><tr>
<td width="33%"><a href="https://github.com/Atheocheung/SisyphusTable/blob/main/hardware/pcb/schematic_mcu.pdf"><img src="assets/img/sch_mcu.png" alt="MCU schematic"></a><br><em>1. STM32G431 MCU (Ellie)</em></td>
<td width="33%"><a href="https://github.com/Atheocheung/SisyphusTable/blob/main/hardware/pcb/schematic_power.pdf"><img src="assets/img/sch_power.png" alt="Power schematic"></a><br><em>2. Power supply (Aiden)</em></td>
<td width="33%"><a href="https://github.com/Atheocheung/SisyphusTable/blob/main/hardware/pcb/schematic_motor_drivers.pdf"><img src="assets/img/sch_drivers.png" alt="Motor driver schematic"></a><br><em>3. Motor drivers (Parthiv)</em></td>
</tr></table>

**Board:** 4-layer, 100 × 80 mm, 1.2 mm thick. Fab files (Gerbers, drill, BOM, pick-and-place) are in [`hardware/pcb/`](https://github.com/Atheocheung/SisyphusTable/tree/main/hardware/pcb).

- **MCU:** STM32G431RBT6 on the internal 16 MHz oscillator, with 100 nF decoupling at each VDD pin plus 4.7 µF bulk, a reset button, and BOOT0 pulled down so it boots from flash. Its CORDIC unit and DWT cycle counter are both used by the motion code.
- **Drivers:** two TMC2209 SilentStepStick modules in standalone STEP/DIR mode. MS1/MS2 tied to GND give 1/8 microstepping, and SPREAD to GND selects the quiet stealthChop mode. EN is shared and has a 10 kΩ pull-up, so the motors stay off during boot; pull-downs on STEP stop stray steps during reset. Each driver has a 100 µF bulk cap on its 12 V supply. The UART line is routed (PC4) but unused. Current is set with each module's Vref potentiometer: I_RMS ≈ 0.707·Vref, so Vref ≈ 0.69–0.71 V gives about 0.5 A RMS.
- **Inputs:** limit switches, button and mode toggle use internal pull-ups (pressed = 0); potentiometers on ADC1.
- **Power:** 12 V / 5 A adapter → 4 A slow-blow fuse (F1) → P-channel MOSFET for reverse-polarity protection (Q1) → a 15 V TVS diode to clamp spikes below the TMC2209's 29 V limit. An AP63203 buck converter makes 3.3 V for the logic. Worst-case load is about 2.4 A (two motors at about 14 W each). A rocker switch on the front panel cuts all power and serves as the emergency stop.

### Board bring-up: problems we found and fixed

![Bench bring-up: PCB wired to the panel controls, a limit switch and the ST-Link](assets/img/bench_bringup.jpg)

*Bench bring-up before the board went into the table: the PCB with both TMC2209 modules, wired to the front-panel controls, a limit switch and a Nucleo's ST-Link (flashing and UART).*

Bring-up followed a staged power-up (current-limited bench supply, then one subsystem at a time). Rev 1 needed four fixes:

| Symptom | Root cause | Fix |
|---|---|---|
| 3V3–GND short at power-up | The J1 barrel-jack footprint used a round drill hole where the real part has an oval (slotted) pin. The ground plane was only cleared around the circle, so the oval slot cut into the plane and shorted it to the other layers, inside the board where it couldn't be seen | Cut the J1 corner off the board; added a panel-mount jack and a rocker switch |
| Drivers didn't respond | Two net names, "3.3V" and "3V3" (both visible on the motor-driver sheet), created two separate nets, so the drivers' logic supply was unpowered | Jumper wires from 3V3 to the driver VDD pins |
| Driver modules didn't line up with the footprint | Footprint orientation swapped | Mounted the modules rotated 180° in female headers |
| Potentiometers saturated at about 2.3 V and gave coarse, clumped readings | **VDDA and VREF+ were never connected to 3V3** in the schematic; they floated at about 2.3 V through the chip | Bodge wire from 3V3 to the VDDA/VREF+ decoupling caps; the pots then read a smooth 0–4095 |

<table><tr>
<td width="33%"><img src="assets/img/barrel_jack_cut.jpg" alt="Barrel jack corner cut off"><br><em>J1 corner cut off the board.</em></td>
<td width="33%"><img src="assets/img/net_jumpers.jpg" alt="Jumper wires on the back of the board"><br><em>Jumpers joining the "3.3V" and "3V3" nets.</em></td>
<td width="33%"><img src="assets/img/vdda_bodge.jpg" alt="VDDA bodge wire at C13 and C16"><br><em>Bodge wire at C13/C16, the VDDA/VREF+ decoupling caps.</em></td>
</tr></table>

The hardest bug was the barrel jack short. With the multimeter, the scope and the bench supply it looked like a mystery: I checked every component downstream of the input and couldn't find anything wrong, because the short wasn't on any part. It was inside the board, where the slotted pin met a ground plane that was never cleared for it. What made bring-up confusing in general was that several problems showed up at once (the short, the split 3V3 net, the flipped driver footprint), so early tests gave mixed results until we fixed them one at a time.

The VDDA/VREF+ problem was easier to find from its symptom: the ADC reached full scale at 2.29 V instead of 3.3 V, which pointed to the ADC reference, and the schematic confirmed that pins 28 and 29 only connected to their decoupling capacitors.

## Mechanical design

![Side view: the gantry runs in the gap under the sand tray](assets/img/table_side.jpg)

*Side view. The gantry runs in the gap between the base and the sand tray, so only the magnet's pull reaches the ball.*

![Three-quarter view showing the gantry under the tray](assets/img/table_34.jpg)

![The original X carriage at the corner, where the belt bound](assets/img/belt_binding.jpg)

*The original X carriage at the motor-mount corner (with the limit switch). The belt here didn't sit at one height, so it bound as the carriage neared the side; we redesigned the X carriage to fix it.*
<!-- TODO: check the belt-binding caption matches what the photo shows -->
**Full CAD assembly** (Fusion; files in [`hardware/cad/`](https://github.com/Atheocheung/SisyphusTable/tree/main/hardware/cad)):

<table><tr>
<td width="50%"><img src="assets/img/cad_closed.jpg" alt="CAD assembly, closed"><br><em>Closed: sand tray and rails on top, controls on the front panel.</em></td>
<td width="50%"><img src="assets/img/cad_open.jpg" alt="CAD assembly, top removed"><br><em>Top removed: motors in two corners, idlers in the other two, the X carriage on its rods, and the PCB on its holder behind the front panel.</em></td>
</tr></table>

<video src="assets/video/cad_assembly.mp4" controls muted loop width="640"></video>

- **Frame:** 1/2 in plywood base and 1/4 in plywood top (painted), 8 mm steel rods, 3D-printed motor mounts, corner idler mounts, Y carriages and X carriage (printed on a Bambu Lab P1S).
- **Belt heights:** in CoreXY, each belt must stay at one height along its whole path (motor pulley → corner idler → Y carriage idler → X carriage clamp). Ours run at 45 mm and 57 mm above the base. The first X carriage clamped the belts at the wrong height, so the belt twisted and bound when the carriage neared a side. We redesigned the X carriage to put both clamps on the belt lines.
- **Squaring:** slotted mounts let us square the gantry before fixing it (rod spacing equal at both ends, diagonals equal).
- **Top:** a 430 × 430 mm sand area bounded by 3D-printed rails with a right-triangle cross-section (vertical face toward the sand). They're split into four identical L-shaped pieces that fit the printer bed.

## Bill of materials

Prices are what we recorded while sourcing parts (Lab 4, Oct–Dec 2026). "—" means we didn't record a price. Parts from the lab's stock show $0.

<!-- TODO (optional): fill in quantities and prices marked — if you know them -->

### Off-board electronics and controls

| Qty | Part | Role | Unit price |
|---|---|---|---|
| 2 | ANET 42SHDC3025-24B NEMA 17 stepper motor | Motors A and B (CoreXY) | $0 (lab stock) |
| 2 | TMC2209 SilentStepStick module | Stepper drivers, plugged into the PCB | $22.99 per 4-pack |
| 2 | 3310Y-001-103L 10 kΩ potentiometer | X / Y position knobs; right knob also sets speed | $4.01 |
| 2 | D2F-01L3 limit switch | X and Y homing | $3.81 |
| 1 | RP3502ABLK momentary button | Next pattern | $2.33 |
| 1 | ANT11SF1CQE toggle switch | Manual / Pattern mode | $2.36 |
| 1 | ST-Link (on a Nucleo board) | Programming and UART debug | $0 (class) |

### Power

| Qty | Part | Role | Unit price |
|---|---|---|---|
| 1 | CUI SDI65-12-UD 12 V / 5 A adapter | Main supply | $0 (recorded) |
| 1 | PJ-002AH barrel jack (panel-mounted) | 12 V input | $0.71 |
| 1 | Panel rocker switch, > 5 A at 12 V DC | Power / emergency stop | $3.29 |
| 1 | Littelfuse 0452004 4 A fuse (bought 3) | F1 (bypassed in rev 1) | $3.26 |
| — | 18–22 AWG wire, 4.8 mm spade crimps | Wiring | $14.04 (wire), $0.33 (crimp) |

### Mechanical

| Qty | Part | Role | Unit price |
|---|---|---|---|
| 1 | 1/2 in (15/32 in) × 24 × 24 in plywood panel | Base | $13.87 |
| 1 | 1/4 in plywood panel | Top (under the sand tray) | — |
| 1 can | Rust-Oleum spray paint | Finish on the wood | — |
| — | 8 mm steel rods, drylin SC8UU linear bearings | Gantry guides | — |
| — | 8×22×7 mm (skate) ball bearings | Idler pulleys | — |
| — | GT2 belt, 20-tooth pulleys, tensioner kit | CoreXY belts | — |
| — | Magnets, steel ball, sand | Drawing | — |
| ~2–2.5 rolls | 3D-printer filament (Bambu Lab P1S) | All printed parts | ~$50 total (estimate) |

### PCB (board-assembled parts)

<details markdown="1">
<summary><strong>PCB bill of materials</strong> (47 board-assembled parts, click to expand)</summary>

| Qty | Value | Designator | Footprint | LCSC Part # |
|---|---|---|---|---|
| 4 | 0 | R10, R12, R14, R16 | 0603 | C21189 |
| 1 | 0.1 uF | C17 | 0603 | C14663 |
| 1 | 10 k | R1 | 0603 | C25804 |
| 1 | 10 uF | C2 | 1206 | C13585 |
| 3 | 100 nF | C3, C18, C19 | 0603 | C14663 |
| 1 | 100 nF 16V | C4 | 1206 | C93194 |
| 6 | 100nF 25V | C8, C9, C10, C11, C12, C15 | 0603 | C14663 |
| 2 | 100uF 35V | C20, C21 | SMD-Can | C3339 |
| 1 | 100uF 35V | C1 | SMD-Can | C128462 |
| 8 | 10k | R3, R4, R5, R6, R9, R11, R13, R15 | 0603 | C25804 |
| 1 | 10nF | C13 | 0603 | C1589 |
| 1 | 1k | R2 | 0603 | C21190 |
| 2 | 1uF | C14, C16 | 0603 | C1592 |
| 2 | 22 | R7, R8 | 0402 | C25092 |
| 1 | 22 uF | C5 | 1206 | C45783 |
| 1 | 22uF | C6 | 1206 | C45783 |
| 1 | 4.7uF | C7 | 0603 | C1705 |
| 1 | 4.7uH | L1 | SMD-6045 | C78804 |
| 1 | Fuse Holder | F1 | SMD | C108518 |
| 1 | AP63203WU-7 | U1 | TSOT-23-6 | C780769 |
| 1 | BZT52C15 | D1 | SOD-123 | C410857 |
| 1 | IRFR5505 | Q1 | TO-252 | C26340 |
| 1 | RED | D3 | 0603 | C2286 |
| 1 | SMBJ15A | D2 | SMB | C83846 |
| 1 | STM32G431RBT6 | U5 | LQFP-64 | C431633 |
| 1 | TE_1734035-1 | J3 | SMD | C428483 |
| 1 | TS-1187A-B-A-B | S1 | SMD-5.1x5.1 | C318884 |

Hand-installed (not in the table): the two TMC2209 driver modules (U2, U3), the barrel jack (J1) and power-switch terminal (J2), pin headers JP1–JP11 / U4 / U6, and test points. Full list: [`BOM.csv`](https://github.com/Atheocheung/SisyphusTable/blob/main/hardware/pcb/BOM.csv), [`partlist_fusion.txt`](https://github.com/Atheocheung/SisyphusTable/blob/main/hardware/pcb/partlist_fusion.txt).
</details>

## Validation and evidence

We tested in stages, the same order the system depends on itself: power first, then the MCU and its inputs, then motion, then the whole table. Most firmware testing ran with the board printing a status line over UART (USART2 through the ST-Link, 115200 baud) every 0.5 s, which we watched in a terminal on the laptop. That readout was the most useful debugging tool we had: it showed the state, position, raw pot readings, step speed and both limit switches at once, so we could see what the firmware thought was happening while the table moved.

```
<STATE> pat=<pattern> pos=<x>,<y> pot=<X raw>,<Y raw> spd=<step_us>us lim=<X>,<Y> <fault reason>
FAULT pat=1 pos=3,20 … lim=0,1 homing failed
```
*The status line format, and a real line from bring-up (middle fields trimmed): homing failed because the limit switch wires were swapped. Watching which switch read pressed in the `lim` field is how we traced it to the wiring.*
<!-- PROMPT: if you have a screenshot of the terminal output, add it here as assets/img/uart_log.png -- it's great evidence. -->

| Stage | Test | Expected | Observed | What it shows |
|---|---|---|---|---|
| Power (Lab 10) | First power-on, current-limited bench supply | Small startup current | Current limit hit almost immediately | A short on the board, traced to the J1 footprint (round drill vs. the jack's oval pin, cutting into the ground plane); cutting off J1 fixed it |
| Power | 3V3 rail | 3.3 V | 3.333 V | The buck converter regulates correctly before anything else gets powered |
| Power | Board current at 12 V, both drivers installed, motors off | A few mA | ≈ 12 mA | No remaining shorts; safe to enable the drivers |
| MCU | Heartbeat LED | 1 s period | 1.00008 s, 50 % duty | Firmware is running, and the 16 MHz HSI clock is accurate |
| MCU | STEP_A / STEP_B test signal (timer bring-up) | 500 Hz | 501.08 Hz / 500.74 Hz, 3.42 V, 50 % duty | The STEP pins reach the drivers at proper 3.3 V logic levels |
| Drivers | Vref on each TMC2209 | ≈ 0.7 V | 0.685 V (U2), 0.707 V (U3) | Motor current set to about 0.5 A RMS, under the motors' rating |
| Drivers | Motor speed at 500 Hz | 1600 steps/rev → 3.2 s/rev | 3.2 s/rev | 1/8 microstepping is configured as designed (MS1/MS2 to GND) |
| Inputs | Limit switches, button, mode toggle (UART readout) | 1 released, 0 pressed | Correct on every input | Wiring and pull-ups are correct; also how we caught the swapped limit-switch wires |
| Inputs | Potentiometers (UART readout) | Full 12-bit range | Saturated at 2.29 V before the fix; full 0–4095 after | Found the floating VDDA/VREF+; the ADC reference is now the real 3.3 V |
| Motion | Homing | Stops at each switch, backs off 3 mm, sets origin | Repeatable from power-up | Both axes, both switches and the CoreXY direction mixing are correct |
| Motion | Manual mode | Ball follows the knobs inside the 5 mm soft limits | Verified | Pots → position → CoreXY → steps works end to end |
| System | Pattern mode | Spiral, rose, spirograph, star; switch, button and speed knob respond between segments | All four shown in the demo (not every one run to completion) | The full drawing pipeline works, and inputs stay responsive while drawing |
| System | A limit switch pressed by hand while the gantry was elsewhere on the table | FAULT, motors off | Went straight to FAULT, reason printed over UART | The safety stop works during normal operation, not just homing |

**Not verified**
- Long-term reliability: we never ran the table for hours to see whether belts loosen, parts wear or position drifts.
- Position accuracy and repeatability were judged by eye, not measured.
- Whether the motors skip steps at the top speed under every pattern; we capped speed instead of testing the limit.

![Top view after a run](assets/img/table_top.jpg)

*Top view after a run. The ball's trail is visible in the sand.*
<!-- TODO: name the pattern shown, if you know it. Optional: add a scope screenshot of STEP pulses -->

## Demonstration videos

<!-- Keep each MP4 under ~50 MB (GitHub rejects files over 100 MB) -->

The first time the rails moved even slightly once everything was screwed into the board was exciting. Watching the gantry follow the potentiometers in manual mode was the moment the table came to life, and once it started drawing patterns, it was honestly mesmerizing to watch.

**1. Manual mode (top removed).** With the top off you can see the CoreXY gantry follow the two knobs: both motors turn together for one axis and opposite for the other.

<video src="assets/video/manual.mp4" controls width="360"></video>

**2. Pattern mode.** The table draws a pattern in the sand on its own.

<video src="assets/video/pattern.mp4" controls width="640"></video>

**What worked:** homing, manual position control, pattern drawing, pattern switching, and the limit-switch fault stop. What didn't: see the limitations below. Homing was shown during the live demo; it isn't in a separate clip.

## Limitations and what we'd do differently

**What remained limited**
- **Noise.** The motors sound a bit like R2-D2, and they're loudest when they change direction (no acceleration ramps, so every reversal is abrupt). Depending on belt tension we also heard belts binding. The drivers are already in their quiet stealthChop mode, so the fix is in the motion profile and the mechanics.
- **Belt slip.** When a belt slips on a motor pulley, the table loses its position. It's open loop (no encoders), so it doesn't notice until it homes again.
- **No acceleration ramps.** The motors start and stop at full speed, so the top speed is capped (about 31 mm/s).
- **Blocking segments.** The CPU is busy while each 2 mm segment is stepped out; inputs are only checked between segments (about every 80 ms).
- **No pause.** Turning the speed knob down only slows the table.
- **Auto-erase is slow.** The erase spiral takes about 10 minutes, so it's turned off.
- **Board rev 1 rework** (bodge wires, a cut-off corner) and the bypassed fuse F1 would not be acceptable in a product.

**20/20 hindsight**

*Mechanical*
- A systematic belt-tensioning procedure, or better, a tensioner built into the design, so both belts start at the same tension and stay there.
- A squarer rail system, and linear bearings with tighter tolerance; ours had more play than we wanted.
- Less distance between the magnet and the underside of the table, for a stronger hold on the ball.
- A larger bed, and finer sand for less friction on the ball.
- Check belt heights in CAD first. Every belt segment has to be level, and checking that in the assembly would have saved an X-carriage redesign.

*Electrical*
- PCB rev 2: a barrel-jack footprint with the correct oval slot and plane clearance (and a DRC check for slotted holes), a fuse on the 12 V input, one consistent 3V3 net name, VDDA and VREF+ tied to 3V3 (through a ferrite bead), a corrected driver footprint, and an ERC pass that flags unconnected power pins.

*Firmware*
- Timer-driven stepping with acceleration ramps: the CPU is free during moves, the table can run faster, and starts and stops are gentler (less noise and less belt slip).
- Use the limit-switch interrupts (already configured) instead of polling, and add a homing timeout.

**Next steps**
- Store Sandify patterns in flash, so the table can draw far more detailed designs than our four equations.
- Build in an LED strip (the 12 V accent strip from our original proposal).
- Add felt on the top to quiet the sound of the ball in the sand.
- Make the steppers quieter: acceleration ramps, and tuning the drivers over their UART line (already routed to PC4).

---

**Repository:** [github.com/Atheocheung/SisyphusTable](https://github.com/Atheocheung/SisyphusTable)
