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
