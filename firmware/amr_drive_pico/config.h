// AMR drive board (Rev A) - Pico 2 firmware configuration.
// Pins match the board schematic. Tunables below are defaults; most can be changed
// at runtime over serial (K, L, I, E commands) and saved to flash with W.
#pragma once

#define FW_VERSION "0.3.0"

// ---------------------------------------------------------------- wheels
// Wheel order everywhere (arrays, telemetry, P command): FL, RL, FR, RR.
// Left side = FL + RL, right side = FR + RR.
#define NUM_WHEELS 4

// DRV8874 in PH/EN mode: EN = PWM (speed), PH = direction.
static const uint8_t PIN_EN[NUM_WHEELS] = {2, 4, 6, 8};
static const uint8_t PIN_PH[NUM_WHEELS] = {3, 5, 7, 9};
static const uint8_t PIN_ENC_A[NUM_WHEELS] = {12, 14, 16, 18};
static const uint8_t PIN_ENC_B[NUM_WHEELS] = {13, 15, 17, 19};

#define PIN_NSLEEP   10   // shared, 100k pull-down on the board (drivers asleep at reset)
#define PIN_NFAULT   11   // shared open-drain, 10k pull-up, active low
#define PIN_SDA      20   // I2C0
#define PIN_SCL      21
#define PIN_LED      22   // blue status LED on the board
#define PIN_VBAT     26   // ADC0, 100k/22k divider, upstream of the e-stop
#define PIN_VMOT     27   // ADC1, 100k/22k divider, downstream of the e-stop
#define PIN_IMU_INT  28   // not used yet (IMU is polled)

// ---------------------------------------------------------------- geometry
#define COUNTS_PER_WHEEL_REV 1320.0f   // 11 PPR x 4 edges x 30:1 gearbox
#define WHEEL_RADIUS_M       0.065f    // 130 mm wheels (for reference; the protocol uses rad/s)

// ---------------------------------------------------------------- power sense
#define DIVIDER_RATIO   (22.0f / 122.0f)
#define ADC_VREF        3.3f
#define ADC_MAX         4095.0f
#define VMOT_MIN_V      6.0f    // below this the motor rail counts as off
#define VMOT_TRIP_FRAC  0.85f   // VMOT < 85% of VBAT  -> e-stop open
#define VMOT_ARM_FRAC   0.92f   // VMOT must be > 92% of VBAT to arm
#define VBAT_LOW_V      10.0f   // 3S at 3.33 V/cell: LOW_BATT flag (warning only)

// Low-battery cutoff, so the motors can't drain the cells too far (there is no BMS yet).
// Uses VBAT smoothed over ~2 s, so a short sag when the motors start doesn't count.
// Note: this only stops the motors. The buck (and a Pi powered from the board) keeps
// drawing from the battery, so unplug it when you're done.
#define VBAT_CUTOFF_V    9.6f    // 3.2 V/cell: below this for BATT_CUTOFF_MS -> disarm
#define VBAT_ARM_MIN_V   9.9f    // 3.3 V/cell: A is refused below this (ERR LOW_BATT)
#define BATT_CUTOFF_MS   5000
#define VBAT_FILTER_S    2.0f    // smoothing time constant
#define VMOT_NOMINAL_V  12.0f   // feedforward is scaled by VMOT_NOMINAL_V / VMOT

// ---------------------------------------------------------------- current sense
// ADS1115 at 0x48 reads IPROPI on AIN0..3 = FL, RL, FR, RR.
// IPROPI = 450 uA/A into 2.94k -> 1.323 V per amp of high-side current.
// The ADC averages over PWM cycles, so this reads roughly motor current x duty.
#define ADS_ADDR        0x48
#define IPROPI_V_PER_A  (450e-6f * 2940.0f)

// ---------------------------------------------------------------- IMU (GY-521 / MPU6050)
#define MPU_ADDR        0x68
#define GYRO_LSB_PER_DPS 65.5f    // +/-500 dps range
#define ACC_LSB_PER_G    16384.0f // +/-2 g range

// ---------------------------------------------------------------- timing
#define PWM_FREQ_HZ      20000
#define PWM_RANGE        1000     // duty units: -1000..1000
#define CONTROL_HZ       100
#define TELEMETRY_HZ     50       // ENC + IMU lines
#define STATUS_HZ        10       // STS line
#define CMD_TIMEOUT_MS   500      // no V/P command for this long -> targets go to 0
#define VEL_WINDOW       4        // velocity = counts over the last 4 control ticks (40 ms)
#define NFAULT_TRIP_MS   100      // nFAULT low this long (with VMOT good) -> FAULT
#define ESTOP_DEBOUNCE   2        // consecutive control ticks of low VMOT before ESTOP
#define HW_WDT_MS        500      // hardware watchdog: firmware hang -> reboot -> drivers asleep

// ---------------------------------------------------------------- stall / dead-encoder guard
// Closed-loop (V) driving only. A wheel that is told to move and is getting real power,
// but whose encoder says it is barely moving (or moving the wrong way), stops everything
// and puts the board in FAULT with "EVT STALL <wheel>". Catches a cracked encoder wire,
// a wrong enc_inv (the wheel runs away), and a jammed wheel. Re-arm with A.
#define STALL_MIN_TARGET 0.3f    // rad/s: ignore tiny commands
#define STALL_SPEED_FRAC 0.25f   // "barely moving" = under 25% of the target speed
#define STALL_MIN_DUTY   200     // ...while the motor gets more than 20% PWM
#define STALL_MS         1000    // for this long -> FAULT
#define STALL_REVERSE    1.0f    // rad/s the wrong way: a runaway, so trip faster...
#define STALL_REVERSE_MS 300     // ...after this long

// ---------------------------------------------------------------- defaults (runtime-tunable)
// Duty units: 1000 = 100% PWM.
#define DEF_KP        30.0f   // duty per rad/s of error
#define DEF_KI        100.0f  // duty per rad of accumulated error
#define DEF_KS        60.0f   // static friction feedforward (duty)
#define DEF_KV        27.0f   // duty per rad/s at 12 V (no-load ~37.7 rad/s at 12 V)
#define DEF_MAX_RAD_S 20.0f   // wheel speed limit, 20 rad/s = 1.3 m/s
#define DEF_ACCEL     20.0f   // rad/s^2 ramp on velocity targets (1.3 m/s^2)
#define I_TERM_MAX    400.0f  // anti-windup clamp (duty)

// Direction flips. Set these with the bench script (I and E commands, then W to save).
// Defaults assume the right-side motors are mirrored, which is typical on skid-steer chassis.
#define DEF_MOTOR_INV {0, 0, 1, 1}
#define DEF_ENC_INV   {0, 0, 1, 1}
