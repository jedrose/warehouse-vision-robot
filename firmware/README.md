# Drive board firmware (Pico 2)

Firmware for the Pico 2 on the [drive board](../hardware/AMR_DriveBoard_v2), plus a bench tool that runs on the Pi.

```
firmware/
  amr_drive_pico/          Arduino sketch (open this folder in the Arduino IDE)
    amr_drive_pico.ino     main firmware
    config.h               pins, limits, default gains and direction flags
    amr_logic.h            parser, quadrature decoding, control math (PC-testable)
  tools/amr_bench.py       bring-up tool, runs on the Pi
  test/                    PC simulation: the real firmware against a simulated robot
```

## What it does

- Drives 4x DRV8874 (PH/EN mode) at 20 kHz PWM.
- Reads all 4 encoders at full 4x resolution: **1320 counts per wheel rev**.
- Per-wheel speed control in **wheel rad/s** (feedforward + PI, 100 Hz, 20 rad/s^2 ramp).
- **E-stop latch.** If the motor rail drops (button pressed), the drivers go to sleep and stay off, even after the button is released, until the Pi sends `A`.
- **Command watchdog.** No `V`/`P` command for 500 ms and the wheels stop. The board stays armed, so the Pi can just resume.
- **Hardware watchdog.** If the firmware hangs, the Pico reboots and the 100k pull-down puts the drivers to sleep.
- Streams encoders, IMU (MPU6050), motor currents (ADS1115) and battery/motor voltages over USB (`/dev/ttyACM0`).

## Build and flash (Arduino IDE 2)

1. File > Preferences > Additional boards manager URLs, add:
   `https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json`
2. Tools > Board > Boards Manager, search "pico", install **Raspberry Pi Pico/RP2040/RP2350** by Earle F. Philhower.
3. Tools > Board > Raspberry Pi Pico/RP2040/RP2350 > **Raspberry Pi Pico 2**.
4. Open `amr_drive_pico/amr_drive_pico.ino`.
5. First flash: hold **BOOTSEL** on the Pico while plugging in USB, then hit Upload. (Or Sketch > Export Compiled Binary and drag the `.uf2` onto the RP2350 drive.) After the first flash, Upload works without BOOTSEL.

You can flash the Pico before it ever goes on the board. Without the board it just reports DISARMED with no battery.

## Bring-up order

Do these in order and stop at the first thing that looks wrong.

1. **Board only, no Pico, no Pi.** Battery through a fuse, e-stop released. Check the green 5 V LED (D4) and measure 5.0 to 5.2 V at the USB-C. Check the green VMOT LED (D3) goes off when you press the e-stop.
2. **Add the Pico** (flashed). Plug its USB into the laptop and open the Serial Monitor. You should see `STS ... DISARMED 12.xx 12.xx ...` ten times a second, with VBAT and VMOT matching your meter.
3. **Add the Pi**: board USB-C to Pi, Pico USB to Pi. Add `usb_max_current_enable=1` to `/boot/firmware/config.txt` first. Copy the tool over with `scp tools/amr_bench.py <user>@<pi-address>:~/` and run `sudo apt install python3-serial`.
4. **Robot on blocks, wheels off the ground** for every step below.
   - `python3 amr_bench.py monitor`: spin each wheel by hand. Its count should change, and `enc_err` should stay 0.
   - `python3 amr_bench.py dircheck`: spins each wheel and asks if it went forward. It works out the direction flags and offers to save them.
   - `python3 amr_bench.py vel 3 3 3`: all four wheels should hold 3 rad/s.
   - `python3 amr_bench.py estop`: press and release the button when told. It must report PASS.
5. **On the ground**: `vel 2 2 2` drives straight at about 13 cm/s. Then tune if needed (below).

## Protocol

ASCII lines over USB serial, newline-terminated. Wheel order is always **FL RL FR RR**.

### Commands (Pi to Pico)

| Cmd | Args | Meaning |
|---|---|---|
| `A` | | Arm. Wakes the drivers. Refused (`ERR NO_VMOT`) if the e-stop is pressed or there's no battery. |
| `D` | | Disarm (drivers asleep). |
| `V` | left right | Wheel speed targets in rad/s (left side = FL+RL, right side = FR+RR). Resend at least every 500 ms. |
| `P` | fl rl fr rr | Raw PWM, -1000..1000, for bench tests. Resend at least every 500 ms. |
| `S` | | Stop now (brake). |
| `R` | | Zero the encoder counts. |
| `G` | | Recalibrate gyro bias (robot must be still). |
| `?` | | Print version, state and config. |
| `K` | kp ki ks kv | Control gains (RAM until `W`). |
| `L` | max_rad_s accel | Speed limit and ramp (RAM until `W`). |
| `I` | 4x 0/1 | Motor direction flips (disarmed only). |
| `E` | 4x 0/1 | Encoder direction flips (disarmed only). |
| `W` | | Save config to flash (disarmed only). |
| `X` | | Back to compiled-in defaults (RAM until `W`). |

Replies: `OK <cmd>` or `ERR <reason>` (`NOT_ARMED`, `NO_VMOT`, `LOW_BATT`, `FAULT`, `ARMED`, `BUSY`, `ARGS`, `UNKNOWN`, `RANGE`, `NO_IMU`, `TOO_LONG`). `V` and `P` don't reply when they succeed.

### Telemetry (Pico to Pi)

| Line | Rate | Fields |
|---|---|---|
| `ENC t c0 c1 c2 c3 w0 w1 w2 w3` | 50 Hz | t in ms, cumulative counts (int32, forward = +), wheel speed rad/s |
| `IMU t gx gy gz ax ay az` | 50 Hz | gyro rad/s (bias removed), accel m/s^2, in the GY-521's own axes |
| `CTL t tgt0..3 duty0..3` | 50 Hz | only while armed: ramped targets and PWM duty, for tuning |
| `STS t STATE vbat vmot i0 i1 i2 i3 flags enc_err` | 10 Hz | STATE is DISARMED / ARMED / ESTOP / FAULT; currents in A |
| `EVT ...` | on change | `BOOT`, `ESTOP`, `FAULT`, `STALL <wheel>`, `BATT_CUTOFF`, `TIMEOUT`, `VMOT_OK`, `GYRO_CAL_DONE` |

`flags` bits (hex): 0x001 CMD_TIMEOUT, 0x002 LOW_BATT (<10 V), 0x004 NFAULT, 0x008 NO_VMOT, 0x010 IMU_OK, 0x020 ADS_OK, 0x040 OPEN_LOOP, 0x080 CFG_FLASH, 0x100 GYRO_CAL.

Currents come from the DRV8874 IPROPI pins. They read roughly motor current x duty, so treat them as a load indicator, not a precise ammeter.

### Status LED (blue, D6)

Short blip every second = disarmed. Solid = armed. Fast blink = e-stop latched. Double blink = driver fault.

A FAULT means a DRV8874 held its fault pin low for 100 ms with the motor rail present: overcurrent from a jammed or stalled wheel, a shorted motor lead, or overheating. Short blips (current-limit retries) are ignored. Fix the cause, then send `A`. Re-arming pulses nSLEEP, which clears latched driver faults.

`EVT STALL <wheel>` also puts the board in FAULT. It means that wheel was told to move (at least 0.3 rad/s), its motor was getting more than 20% PWM, and its encoder read under a quarter of the target speed for 1 s, or read the wrong way at over 1 rad/s for 0.3 s. Without this check, a dead encoder makes the speed loop push that motor harder and harder. On the bench, a cracked RL encoder joint read 0 rad/s while its duty climbed to 670 and the wheel spun much faster than the others. Usual causes: a broken encoder wire or joint (A or B), a wrong `enc_inv` (run `dircheck` again), or a jammed wheel. The thresholds are `STALL_*` in `config.h`. Open-loop `P` commands are not checked.

Low-battery cutoff: VBAT is smoothed over about 2 s. If it stays under 9.6 V (3.2 V per cell) for 5 s while armed, the drivers go to sleep, the board drops to DISARMED and sends `EVT BATT_CUTOFF`. `A` is refused with `ERR LOW_BATT` until VBAT is back over 9.9 V. A short sag when the motors start doesn't count. This only stops the motors: the 5 V supply (and a Pi powered from the board) keeps drawing from the battery, so unplug it when you're done. The `LOW_BATT` flag (warning only) uses the same smoothed value at 10.0 V.

## Tuning

Defaults: kp 30, ki 100, ks 60, kv 27, max 20 rad/s, ramp 20 rad/s^2. They were tuned on a simulated XR520Y (about 5% overshoot), so expect to adjust them on the real robot.

- `vel 3 3 3` prints target, measured speed and duty for each wheel.
- Measured speed sits below target and duty looks low: raise `kv`.
- Wheels won't start at slow speeds: raise `ks`.
- Overshoot or oscillation: lower `kp`, then `ki`.
- `python3 amr_bench.py tune 30 100 60 27 --save` sets the gains and saves them.

## Odometry constants for the Pi side

- 1320 counts per wheel rev, wheel radius 0.065 m (0.408 m circumference): 0.309 mm per count.
- Track width: measure from the centre of the left tyres to the centre of the right tyres.
- Skid-steer slips when turning, so fuse the IMU's `gz` for heading.

## PC simulation

`test/` builds the real firmware against fake Arduino headers and a physics model (4 DC motors with encoders, DRV8874 sleep/brake/current limit, battery, e-stop, MPU6050, ADS1115):

```
cd test && g++ -std=gnu++17 -O2 -Istubs -x c++ sim_main.cpp -o sim && ./sim
```

It covers arming rules, speed tracking, the e-stop latch, the watchdog, open-loop mode, config save and the IMU. `sim_pty.cpp` runs the same thing in real time on a virtual serial port, so `amr_bench.py` can be tested without hardware (Linux).
