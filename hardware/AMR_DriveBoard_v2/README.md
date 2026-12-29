# AMR Drive Board (Rev A)

A 116 x 84 mm, 4-layer board that runs the robot's four motors and powers the Raspberry Pi 5. It bolts to four existing holes at the rear of the chassis deck.

The board is labelled "v2" on the silkscreen. It is the first version to be built.

## What's on it

- **Motors:** 4x DRV8874, one per motor, limited to about 2.5 A each
- **Controller:** Raspberry Pi Pico 2, socketed
- **5 V supply:** LM61460 buck converter for the Pi 5 (USB-C) and the Pico
- **Sensing:** ADS1115 for motor current, header for a GY-521 IMU
- **Expansion:** Qwiic connector, UART header, 5 V header

Power path:

```
battery -> XT60 -> 15 A fuse -> VBAT -> e-stop (normally closed) -> VMOT -> motor drivers
                                  \-> 5 V buck -> Pi 5 and Pico
```

The Pi stays on when the e-stop is pressed.

**Battery polarity:** on the XT60, the end with the angled corners is ground and the flat end is positive. The silkscreen marks both.

## Files

| Path | Contents |
|---|---|
| `AMR_DriveBoard.kicad_pro` | KiCad project (7 or newer) |
| `AMR_DriveBoard_schematic.pdf` | Schematic, all sheets |
| `AMR.kicad_sym`, `AMR.pretty/` | Custom symbols and footprints |
| `fab/` | Gerbers, BOM and placement file for JLCPCB, plus the hand-solder list |
| `layout/` | Board renders and a 1:1 fit-check print |

## Known issue: L1 footprint

The L1 pads are too close together for the Coilcraft XAL7030-472 shown in the schematic. KiCad's stock footprint puts the pad centres at ±1.47 mm, and they should be at ±2.26 mm.

Rev A uses a smaller inductor that fits the pads as drawn: **cjiang FEXL0430A-4R7M (LCSC C5378486)**. The BOM already lists it. Rev B should fix the footprint and go back to the XAL7030.

## Known issue: motor connectors

The XR520Y motor cables end in **JST PH (2.0 mm) 6-pin** plugs, but J3-J6 are **JST XH (2.5 mm)** footprints. The plugs don't fit the XH headers, and PH headers don't fit the holes.

For Rev A, cut the plugs off and solder the six wires straight into J3-J6, or use PH-to-XH 6-pin adapter cables wired straight through. Pin order on the board (pin 1 is the square pad): 1 motor +, 2 encoder VCC (3.3 V), 3 encoder B, 4 encoder A, 5 GND, 6 motor -. Swapping VCC and GND, or putting a motor wire on an encoder pin, can damage the encoder or the Pico. Rev B should use JST PH 2.0 mm footprints.

The cable colors just alternate red and black, so they don't tell you which wire is which. To check a cable before cutting it (motor end plugged into the motor, nothing else connected):

- The two outer wires are the motor. They read a few to about 100 ohms to each other, jumping around as the brushes move.
- The encoder has 10 k pull-ups from VCC to both signal wires. The second wire in from one end reads about 10.0 k to each of the two middle wires: that one is VCC. The second wire in from the other end reads about 13 k: that one is GND.
- On this build the front-left cable counted black, red, black, red, black, red from the square pad (motor +, VCC, B, A, GND, motor -). Check each cable anyway.

After soldering, with the Pico out and only that motor connected: TP6 to pin 3 should read about 10 k, TP3 to pin 3 about 13 k (probe direction matters for that one), and TP3 to pin 5 should beep. Use enough solder that it shows on both sides of the board, and tape or glue the cable down near the connector: the thin wires snap at the joint if the cable can pull on them.

Two faults seen during bring-up and what they looked like:

- A solder bridge between neighboring pins: that driver reports `FAULT` the moment it is enabled and the wheel never moves.
- A bad joint on an encoder signal pin: the wheel spins both ways on command, but the count only goes one way, so closed-loop control runs that wheel to full speed. Reflow pins 3 and 4, then run `amr_bench.py dircheck` again.

Leave a little slack in each motor cable when mounting the board, and run `dircheck` after any rewiring.

## Known issue: hard-to-solder power pads

The XT60, fuse holder and e-stop terminal sit on large copper areas with no thermal relief. A small fixed-temperature iron can't heat them. A 65 W iron (a Pinecil on a USB-C PD charger worked) at 420-450 °C, flux and a minute of hair-dryer preheat did. Rev B should add thermal reliefs on those pads.

## Ordering from JLCPCB

1. **PCB:** upload `fab/AMR_DriveBoard_v2_gerbers.zip`. Choose 4 layers, 1.6 mm, 1 oz outer copper, tented vias.
2. **Assembly:** top side only. Upload `fab/BOM_JLC.csv` and `fab/CPL_JLC.csv`.
3. **Placement preview:** check pin 1 and polarity on U1-U6, D1-D6, C1 and C2 before paying.
4. **Hand-soldered parts:** order everything in `fab/HAND_SOLDER_PARTS.csv` separately.

Print `layout/AMR_board_fitcheck_1to1.pdf` at 100% first and lay it on the deck to check the holes. Measure the print, since some printers scale it down.

## Before first power-up

1. Mount the board on standoffs at least 10 mm tall so the through-hole pins can't touch the aluminium deck.
2. Check each motor cable with a meter. It should be straight through, pin 1 to pin 1.
3. With no battery connected, check that VBAT, VMOT and 5 V are not shorted to ground.
4. Follow the bring-up order in the [firmware README](../../firmware/README.md#bring-up-order).
