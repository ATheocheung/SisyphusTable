# PCB: SisyphusTable_Power, rev 1 (as built)

4-layer board, 100 × 80 mm, 1.2 mm thick. Designed in Autodesk Fusion Electronics (EAGLE 9.7 format).
Fab outputs generated 2026-11-09.

| File | What it is |
|---|---|
| `schematic_mcu.pdf` | Sheet 1: STM32G431 MCU, SWD header, inputs (Ellie Hintzman) |
| `schematic_power.pdf` | Sheet 2: 12 V input, fuse, reverse-polarity FET, TVS, 3.3 V buck (Aiden Theocheung) |
| `schematic_motor_drivers.pdf` | Sheet 3: two TMC2209 driver modules (Parthiv Keshav) |
| `pcb_layout.pdf` | 2D board layout |
| `gerbers_rev1.zip` | Gerbers (4 copper layers, mask, paste, silkscreen, outline) + Excellon drill file. This is what was sent to the board house |
| `odb_rev1.zip` | Same board in ODB++ format |
| `BOM.csv` / `BOM.xlsx` | Board-assembled (SMT) parts with LCSC part numbers |
| `pick_and_place_top.txt` | Part positions and rotations (top side) |
| `partlist_fusion.txt` | Full part list exported from Fusion, including hand-installed parts |

**Hand-installed parts (not in BOM.csv):** J1 barrel jack (PJ-002AH; its corner was later cut off the board), J2 power-switch terminal (TB002), U2/U3 TMC2209 SilentStepStick modules, pin headers JP1–JP11, U4 (SWD) and U6, test points TP1–TP9.

**Rev 1 is not drop-in correct.** See "Board rev 1 rework" in the main README for the four fixes it needs (3V3 net split, driver footprint orientation, J1 short, VDDA/VREF+ unconnected).
