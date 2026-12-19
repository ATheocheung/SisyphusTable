---
layout: default
title: Sisyphus Sand Table
---

# Sisyphus Sand Table: ME 5305 Term Project

**Mecha 03:** Aiden Theocheung · Ellie Hintzman · Parthiv Keshav

➡️ **[Project repository (firmware, PCB and CAD files)](https://github.com/Atheocheung/SisyphusTable)**

<!-- TODO: hero photo of the finished table with a drawn pattern -->
![Finished table drawing a pattern](assets/img/table_top.jpg)

## Contents
1. [What it does](#what-it-does)
2. [System design](#system-design)
3. [How it draws](#how-it-draws)
4. [Firmware: the state machine](#firmware-the-state-machine)
5. [Electronics and PCB](#electronics-and-pcb)
6. [Mechanical design](#mechanical-design)
7. [Validation and evidence](#validation-and-evidence)
8. [Demonstration videos](#demonstration-videos)
9. [Limitations and what we'd do differently](#limitations-and-what-wed-do-differently)

---

## What it does

A magnet on a gantry hidden under the table drags a steel ball through a layer of sand, leaving a trail. The table has two modes, selected by a toggle switch on the front panel:

- **Manual mode:** two knobs set the ball's X and Y position directly, so you can draw by hand.
- **Pattern mode:** the table draws mathematical patterns (spiral, 5-petal rose, spirograph, 8-point star). A button cycles through them, and a knob sets the drawing speed. Turning the speed knob all the way down pauses the drawing.

The table homes itself at power-up using two limit switches, so it always knows where the ball is.

<!-- TODO: front panel photo, labeled (power rocker, mode toggle, pattern button, knobs) -->
![Front panel](assets/img/front_panel.jpg)

## System design

![System block diagram](assets/diagrams/system_block.svg)

The design splits into three subsystems that have to agree:

- **Electronics:** a custom STM32G431 PCB with two TMC2209 stepper drivers, powered from a 12 V adapter through a panel jack and a rocker switch that serves as the emergency stop.
- **Firmware:** a state machine that homes the table, reads the user inputs, generates patterns with the MCU's hardware CORDIC unit, and turns every move into synchronized step pulses for both motors.
- **Mechanical:** a CoreXY gantry on 8 mm rods. Two belts move one carriage that carries the magnet. The sand sits in a 430 × 430 mm tray on top.

### Key design choice: CoreXY

In a CoreXY gantry, **both motors stay fixed in the corners** and two crossing belts move the carriage. Neither motor rides on a moving axis, so the moving mass is small and no motor cables move. The trade-off is that each motor moves *both* axes, so the firmware has to mix them:

```
Motor A = ΔX + ΔY        Motor B = ΔX − ΔY
```

Pure X motion turns both motors the same direction; pure Y motion turns them in opposite directions. The two belts also have to be **equally tensioned**, or the gantry skews out of square.

## How it draws

Every curve is drawn as a chain of **short straight segments, about 2 mm long**. In Pattern mode, each pass of the main loop draws one segment:

![Drawing pipeline](assets/diagrams/drawing_pipeline.svg)

### 1. Patterns in polar form

Each pattern is a radius as a function of angle, centered on the table (maximum radius 145 mm):

| Pattern | Equation | Points |
|---|---|---|
| Spiral | r = p·θ / 2π, pitch p = 6.5 mm | θ steps so segments stay ~2 mm |
| Rose | r = R·\|cos 5θ\| | 720 |
| Spirograph | sum of two rotating vectors: 0.62R at angle t, plus 0.37R at angle −1.4t | 1400 (5 turns) |
| Star | r = R·(0.64 + 0.35·cos 8θ) | 800 |

<!-- TODO: if you only demo 3 patterns, say which -->

### 2. Hardware CORDIC: polar to Cartesian

The STM32G4 has a **CORDIC co-processor** that computes trigonometric functions in hardware. Given an angle and a radius, it returns r·cos θ and r·sin θ, which is exactly the polar → (x, y) conversion, in a few clock cycles and without loading the CPU. Inputs are fixed-point q1.31, so the angle is scaled to −π…π → −1…1 and the radius is kept just below 1.0:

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

`Motion_MoveTo()` clamps the target to the safe area (5 mm from each end of travel) and converts millimeters to steps (40 steps/mm: 1/8 microstepping, 20-tooth GT2 pulley). `move_steps()` then mixes the move into motor A and B steps and runs **Bresenham's algorithm**: the motor with more steps steps on every tick, and the other steps proportionally, spread evenly by an error accumulator. Both motors finish at the same moment, so the path is a straight line. For example, 40 steps on A and 10 on B means B steps on every 4th tick.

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

Step timing uses the Cortex-M4 **DWT cycle counter** for microsecond delays. The wait between ticks (`step_us`) is what the speed knob sets: 2500 µs (about 10 mm/s) to 800 µs (about 31 mm/s).

**Blocking vs. non-blocking:** each 2 mm segment is stepped out in a blocking loop (about 80 ms at 25 mm/s), but the pattern generator itself is non-blocking. It only commits to one segment at a time, so the state machine checks the mode switch, button and speed knob between segments. An earlier version drew a whole spiral in one call and ignored every input for minutes.

## Firmware: the state machine

![Application FSM](assets/diagrams/fsm.svg)

| State | What it does |
|---|---|
| **INIT** | Calibrates the ADC, starts with the drivers disabled (EN high) |
| **HOMING** | Moves clear of the switches, finds the X limit switch and backs off 3 mm, moves X clear again, then finds the Y switch and backs off. Sets the origin |
| **READY** | Motors holding position; reads the mode toggle |
| **MANUAL** | Knob position → target position. The carriage chases the target in ≤ 2 mm chunks with a 1 mm deadband, so it stays responsive and ignores ADC noise |
| **PATTERN** | One pattern segment per loop pass. Button = next pattern; speed knob = step interval; knob at minimum = paused |
| **FAULT** | Motors disabled. Entered if homing fails or a limit switch is hit while drawing. Exit by power-cycling |

The FSM is a `switch` statement in the main loop. Because every state does a small amount of work and returns, inputs are checked continuously:

```c
case ST_PATTERN:
    if (!pattern_selected()) { set_state(ST_READY); break; }
    if (button_pressed())   { current_pat = next_pattern(current_pat);
                              Motion_PatternStart(current_pat); }
    speed_us = pattern_speed_us();
    if (speed_us == 0) { HAL_Delay(20); break; }          /* paused */
    mst = Motion_PatternStep(speed_us, &done);
    if (done) { current_pat = next_pattern(current_pat);
                Motion_PatternStart(current_pat); }
    break;
```

The pattern button is debounced in software (50 ms) by polling, and the potentiometers are averaged over 8 ADC samples.

## Electronics and PCB

<!-- TODO: PCB photo (populated, with the bodge wires visible) and a schematic/layout screenshot -->
![Populated PCB](assets/img/pcb.jpg)

- **MCU:** STM32G431RBT6 on the internal 16 MHz oscillator. Its CORDIC unit and DWT cycle counter are both used by the motion code.
- **Drivers:** two BTT TMC2209 modules in standalone STEP/DIR mode at 1/8 microstepping. Current is set with the Vref potentiometer: I_RMS ≈ 0.707·Vref for these modules, so Vref ≈ 0.69–0.71 V gives about 0.5 A RMS, under the motors' 0.9 A rating.
- **Inputs:** limit switches, button and mode toggle use internal pull-ups (pressed = 0); potentiometers on ADC1.
- **Power:** 12 V into a reverse-polarity protection FET and a 3V3 regulator; 12 V goes straight to the drivers' motor supply. A rocker switch on the front panel cuts all power and serves as the emergency stop.

### Board bring-up: problems we found and fixed

Bring-up followed a staged power-up (current-limited bench supply, then one subsystem at a time). Rev 1 needed four fixes:

| Symptom | Root cause | Fix |
|---|---|---|
| 3V3–GND short at power-up | The on-board barrel jack (J1) footprint shorted the 3V3 and GND copper | Removed J1; added a panel-mount jack and a rocker switch |
| Drivers didn't respond | Two net names, "3.3V" and "3V3", created two separate nets, so the drivers' logic supply was unpowered | Jumper wires from 3V3 to the driver VDD pins |
| Driver modules didn't line up with the footprint | Footprint orientation swapped | Mounted the modules rotated 180° in female headers |
| Potentiometers saturated at about 2.3 V and gave coarse, clumped readings | **VDDA and VREF+ were never connected to 3V3** in the schematic; they floated at about 2.3 V through the chip | Bodge wire from 3V3 to the VDDA/VREF+ decoupling caps; the pots then read a smooth 0–4095 |

The VDDA/VREF+ problem is a good example of debugging from the symptom: the ADC reached full scale at 2.29 V instead of 3.3 V, which pointed to the ADC reference, and the schematic confirmed that pins 28 and 29 only connected to their decoupling capacitors.

## Mechanical design

<!-- TODO: CAD screenshot of the gantry assembly -->
![Gantry CAD](assets/img/gantry_cad.png)

- **Frame:** plywood base, 8 mm steel rods, 3D-printed motor mounts, corner idler mounts, Y carriages and X carriage (printed on a Bambu Lab P1S).
- **Belt heights:** in CoreXY, each belt must stay at one height along its whole path (motor pulley → corner idler → Y carriage idler → X carriage clamp). Ours run at **45 mm** and **57 mm** above the base. The first X carriage clamped the belts at the wrong height, so the belt twisted and bound when the carriage neared a side. We redesigned the X carriage to put both clamps on the belt lines.
- **Squaring:** slotted mounts let us square the gantry before fixing it (rod spacing equal at both ends, diagonals equal).
- **Top:** a 430 × 430 mm sand area bounded by 3D-printed rails with a right-triangle cross-section (vertical face toward the sand). They're split into four identical L-shaped pieces that fit the printer bed.

## Validation and evidence

| Test | Expected | Measured / observed |
|---|---|---|
| 3V3 rail | 3.3 V | 3.333 V |
| Board current at 12 V, both drivers installed, motors off | a few mA | ≈ 12 mA |
| Heartbeat LED (firmware alive) | 1 s period | 1.00008 s, 50 % duty |
| STEP_A / STEP_B test frequency (timer bring-up) | 500 Hz | 501.08 Hz / 500.74 Hz, 3.42 V, 50 % duty |
| Driver Vref (current setting) | ≈ 0.7 V | 0.685 V (U2), 0.707 V (U3) |
| Motor speed at 500 Hz, 1/8 step | 1600 steps/rev → 3.2 s/rev | 3.2 s/rev |
| Limit switches, button, mode toggle | released 1 / pressed 0 | as expected on all inputs |
| Potentiometers | 0–4095 over the full turn | 0–4095 after the VDDA/VREF+ fix (saturated at 2.29 V before) |
| Homing | stops at each switch, backs off, origin set | repeatable from power-up |
| Manual mode | ball follows the knobs inside the soft limits | verified |
| Pattern mode | spiral, rose, spirograph, star; switch, button and speed knob respond between segments | verified in sand |
| Fault | limit switch pressed while drawing → motors off | verified |

<!-- TODO: add a scope screenshot of STEP pulses and a photo of a finished pattern -->

## Demonstration videos

<!-- TODO: upload short clips (MP4 under ~50 MB) to docs/assets/video/, or use unlisted YouTube links -->

**1. Power-up and homing.** Watch the carriage find each limit switch, back off, and stop at the origin.

<video src="assets/video/homing.mp4" controls width="640"></video>

**2. Manual mode.** The ball follows the two knobs.

<video src="assets/video/manual.mp4" controls width="640"></video>

**3. Pattern mode.** A full pattern; the button switches patterns and the knob changes speed.

<video src="assets/video/pattern.mp4" controls width="640"></video>

## Limitations and what we'd do differently

**What remained limited:**
- **No acceleration ramps.** The motors start and stop at full speed, so the top speed is capped (about 31 mm/s) to avoid skipped steps.
- **Open loop.** There are no encoders; skipped steps go unnoticed until the next homing.
- **Blocking segments.** The CPU is busy while each 2 mm segment is stepped out. Inputs are only checked between segments (about every 80 ms).
- **Auto-erase is slow.** A tight erase spiral before each pattern takes about 10 minutes, so it's off by default.
- **Board rev 1 rework** (bodge wires and a bypassed on-board fuse) would not be acceptable in a product.

**20/20 hindsight:**
- **PCB rev 2:** one consistent 3V3 net name, VDDA and VREF+ tied to 3V3 (through a ferrite bead), a corrected driver footprint, a fixed barrel-jack footprint, and an ERC pass that flags unconnected power pins.
- **Timer-driven stepping** with trapezoidal acceleration, so the CPU is free during moves and the table can run faster.
- **Measure belt heights in CAD first.** Every belt segment has to be level, and checking that in the assembly would have saved a carriage redesign.
- **Use the limit-switch EXTI interrupts** (already configured) instead of polling, and add a homing timeout.

---

**Repository:** [github.com/Atheocheung/SisyphusTable](https://github.com/Atheocheung/SisyphusTable)
