// AMR drive board (Rev A) firmware for the Raspberry Pi Pico 2.
// Build with the Arduino-Pico core (Earle Philhower), board "Raspberry Pi Pico 2".
//
// What it does:
//   - drives 4x DRV8874 (PH/EN mode) with 20 kHz PWM
//   - reads 4 quadrature encoders at full 4x resolution (1320 counts per wheel rev)
//   - per-wheel velocity control (feedforward + PI) in wheel rad/s
//   - e-stop latch: if the motor rail (VMOT) drops, drivers sleep and stay off
//     until the Pi sends "A" again. Releasing the button never restarts motors.
//   - command watchdog: no V/P command for 500 ms -> wheels stop
//   - hardware watchdog: firmware hang -> reboot -> drivers asleep (nSLEEP pull-down)
//   - streams encoders, IMU (MPU6050), currents (ADS1115) and battery voltages over USB
// Protocol: see README.md.

#include <Arduino.h>
#include <stdarg.h>
#include <Wire.h>
#include <EEPROM.h>
#include <hardware/gpio.h>
#include "config.h"
#include "amr_logic.h"

using namespace amr;

// ---------------------------------------------------------------- state
enum State : uint8_t { ST_DISARMED, ST_ARMED, ST_ESTOP, ST_FAULT };
static const char *STATE_NAME[] = {"DISARMED", "ARMED", "ESTOP", "FAULT"};

enum Flags : uint16_t {
  F_CMD_TIMEOUT = 1 << 0,  // watchdog zeroed the targets (no V/P for 500 ms)
  F_LOW_BATT    = 1 << 1,  // VBAT under VBAT_LOW_V
  F_NFAULT      = 1 << 2,  // nFAULT pin is low right now
  F_NO_VMOT     = 1 << 3,  // motor rail is off (e-stop open or no battery)
  F_IMU_OK      = 1 << 4,
  F_ADS_OK      = 1 << 5,
  F_OPEN_LOOP   = 1 << 6,  // running raw P duties
  F_CFG_FLASH   = 1 << 7,  // config came from flash (else defaults)
  F_GYRO_CAL    = 1 << 8,  // gyro bias calibration in progress
};

static State state = ST_DISARMED;
static uint16_t flags = 0;
static Config cfg;

// encoders (written in ISRs)
static volatile int32_t enc_raw[NUM_WHEELS];
static volatile uint32_t enc_err[NUM_WHEELS];
static volatile uint8_t enc_ab[NUM_WHEELS];

// control
static WheelCtl ctl[NUM_WHEELS];
static float open_duty[NUM_WHEELS];
static float duty_out[NUM_WHEELS];
static int32_t count_hist[NUM_WHEELS][VEL_WINDOW + 1];
static uint8_t hist_idx = 0;
static int32_t counts[NUM_WHEELS];
static float vel[NUM_WHEELS];
static uint32_t last_motion_cmd_ms = 0;
static uint8_t estop_debounce = 0;
static uint16_t nfault_low_ms = 0;
static uint16_t stall_ms[NUM_WHEELS];     // how long each wheel has looked stalled
static uint16_t reverse_ms[NUM_WHEELS];   // how long each wheel has read the wrong way
static const char *WHEEL_NAME[NUM_WHEELS] = {"FL", "RL", "FR", "RR"};
static bool vmot_back_reported = true;

// sensing
static float vbat = 0, vmot = 0;
static float vbat_filt = 0;          // VBAT smoothed over VBAT_FILTER_S
static uint16_t low_batt_ms = 0;      // how long vbat_filt has been under the cutoff
static float amps[NUM_WHEELS];
static uint8_t ads_ch = 0;
static bool ads_started = false;
static float gyro[3], accel[3], gyro_bias[3];
static uint8_t mpu_whoami = 0;
static int16_t cal_left = 0;
static float cal_sum[3];
static uint32_t imu_retry_ms = 0;

static uint32_t last_err_ms = 0;
static const float TWO_PI_F = 6.2831853f;

// ---------------------------------------------------------------- output helpers
static void send_line(const char *s) {
  size_t n = strlen(s);
  if ((size_t)Serial.availableForWrite() < n + 1) return;  // never block the control loop
  Serial.write(s, n);
  Serial.write('\n');
}

static void sendf(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  send_line(buf);
}

// ---------------------------------------------------------------- encoders
static inline uint8_t read_ab(int i) {
  uint32_t all = gpio_get_all();
  return (uint8_t)((((all >> PIN_ENC_A[i]) & 1u) << 1) | ((all >> PIN_ENC_B[i]) & 1u));
}

template <int I>
static void enc_isr() {
  uint8_t ab = read_ab(I);
  int8_t d = QUAD_TABLE[(enc_ab[I] << 2) | ab];
  if (d == 2) enc_err[I]++;
  else enc_raw[I] += d;
  enc_ab[I] = ab;
}

static void encoders_begin() {
  for (int i = 0; i < NUM_WHEELS; i++) {
    pinMode(PIN_ENC_A[i], INPUT_PULLUP);
    pinMode(PIN_ENC_B[i], INPUT_PULLUP);
  }
  delay(2);
  for (int i = 0; i < NUM_WHEELS; i++) enc_ab[i] = read_ab(i);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[0]), enc_isr<0>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B[0]), enc_isr<0>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[1]), enc_isr<1>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B[1]), enc_isr<1>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[2]), enc_isr<2>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B[2]), enc_isr<2>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[3]), enc_isr<3>, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B[3]), enc_isr<3>, CHANGE);
}

static void read_counts(int32_t out[NUM_WHEELS]) {
  noInterrupts();
  for (int i = 0; i < NUM_WHEELS; i++) out[i] = enc_raw[i];
  interrupts();
  for (int i = 0; i < NUM_WHEELS; i++)
    if (cfg.enc_inv[i]) out[i] = -out[i];
}

static uint32_t total_enc_err() {
  uint32_t s = 0;
  for (int i = 0; i < NUM_WHEELS; i++) s += enc_err[i];
  return s;
}

static void reset_velocity_history() {
  read_counts(counts);
  for (int i = 0; i < NUM_WHEELS; i++) {
    for (int k = 0; k <= VEL_WINDOW; k++) count_hist[i][k] = counts[i];
    vel[i] = 0;
  }
}

// ---------------------------------------------------------------- motors
static void set_motor(int i, float duty) {
  duty_out[i] = duty;
  if (cfg.motor_inv[i]) duty = -duty;
  int d = (int)lroundf(fabsf(duty));
  if (d > PWM_RANGE) d = PWM_RANGE;
  digitalWrite(PIN_PH[i], duty >= 0 ? HIGH : LOW);
  analogWrite(PIN_EN[i], d);
}

static void all_outputs_zero() {
  for (int i = 0; i < NUM_WHEELS; i++) {
    set_motor(i, 0);
    ctl[i].reset();
    open_duty[i] = 0;
  }
  flags &= ~F_OPEN_LOOP;
}

static void drivers_sleep() {
  all_outputs_zero();
  digitalWrite(PIN_NSLEEP, LOW);
}

// Wake with a short low pulse first, which also clears any latched driver fault.
static void drivers_wake() {
  all_outputs_zero();
  digitalWrite(PIN_NSLEEP, LOW);
  delayMicroseconds(100);
  digitalWrite(PIN_NSLEEP, HIGH);
  delay(2);  // DRV8874 wake time is ~1 ms
}

// ---------------------------------------------------------------- power sense
static float read_volts(int pin) {
  uint32_t s = 0;
  for (int k = 0; k < 4; k++) s += analogRead(pin);
  return (s / 4.0f) * (ADC_VREF / ADC_MAX) / DIVIDER_RATIO;
}

static void update_power() {
  vbat = read_volts(PIN_VBAT);
  vmot = read_volts(PIN_VMOT);
  vbat_filt = filter_vbat(vbat_filt, vbat, 1.0f / CONTROL_HZ, VBAT_FILTER_S);
  if (vmot_tripped(vbat, vmot, VMOT_MIN_V, VMOT_TRIP_FRAC)) flags |= F_NO_VMOT;
  else flags &= ~F_NO_VMOT;
  if (vbat_filt > VMOT_MIN_V && vbat_filt < VBAT_LOW_V) flags |= F_LOW_BATT;
  else flags &= ~F_LOW_BATT;
}

// ---------------------------------------------------------------- I2C helpers
static bool i2c_write8(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

static bool i2c_write16(uint8_t addr, uint8_t reg, uint16_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write((uint8_t)(v >> 8));
  Wire.write((uint8_t)(v & 0xFF));
  return Wire.endTransmission() == 0;
}

static bool i2c_read(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)Wire.read();
  return true;
}

// ---------------------------------------------------------------- ADS1115 (motor currents)
static uint16_t ads_config(uint8_t ch) {
  // OS=start, MUX=AINch vs GND, PGA=+/-4.096 V, single-shot, 860 SPS, comparator off
  return 0x8000 | (uint16_t)((4 + ch) << 12) | (1 << 9) | (1 << 8) | (7 << 5) | 0x0003;
}

static void ads_begin() {
  if (i2c_write16(ADS_ADDR, 0x01, ads_config(0))) {
    flags |= F_ADS_OK;
    ads_ch = 0;
    ads_started = true;
  } else {
    flags &= ~F_ADS_OK;
  }
}

// Called every control tick (10 ms): read the finished conversion, start the next channel.
static void ads_tick() {
  if (!(flags & F_ADS_OK)) return;
  if (ads_started) {
    uint8_t b[2];
    if (!i2c_read(ADS_ADDR, 0x00, b, 2)) { flags &= ~F_ADS_OK; return; }
    int16_t raw = (int16_t)((b[0] << 8) | b[1]);
    float volts = raw * (4.096f / 32768.0f);
    amps[ads_ch] = volts / IPROPI_V_PER_A;
  }
  ads_ch = (ads_ch + 1) % NUM_WHEELS;
  ads_started = i2c_write16(ADS_ADDR, 0x01, ads_config(ads_ch));
  if (!ads_started) flags &= ~F_ADS_OK;
}

// ---------------------------------------------------------------- MPU6050
static bool mpu_begin() {
  uint8_t who = 0;
  if (!i2c_read(MPU_ADDR, 0x75, &who, 1)) return false;
  mpu_whoami = who;
  bool ok = i2c_write8(MPU_ADDR, 0x6B, 0x01)     // wake, PLL on gyro X
         && i2c_write8(MPU_ADDR, 0x1A, 0x03)     // DLPF ~44 Hz
         && i2c_write8(MPU_ADDR, 0x19, 0x09)     // 100 Hz sample rate
         && i2c_write8(MPU_ADDR, 0x1B, 0x08)     // gyro +/-500 dps
         && i2c_write8(MPU_ADDR, 0x1C, 0x00);    // accel +/-2 g
  return ok;
}

static void gyro_cal_start() {
  cal_left = 100;  // 1 s at 100 Hz
  cal_sum[0] = cal_sum[1] = cal_sum[2] = 0;
  flags |= F_GYRO_CAL;
}

static void imu_tick() {
  if (!(flags & F_IMU_OK)) {
    if (millis() - imu_retry_ms > 1000) {
      imu_retry_ms = millis();
      if (mpu_begin()) { flags |= F_IMU_OK; gyro_cal_start(); }
    }
    return;
  }
  uint8_t b[14];
  if (!i2c_read(MPU_ADDR, 0x3B, b, 14)) { flags &= ~F_IMU_OK; imu_retry_ms = millis(); return; }
  int16_t r[7];
  for (int k = 0; k < 7; k++) r[k] = (int16_t)((b[2 * k] << 8) | b[2 * k + 1]);
  const float g_to_ms2 = 9.80665f / ACC_LSB_PER_G;
  const float lsb_to_rads = (3.14159265f / 180.0f) / GYRO_LSB_PER_DPS;
  for (int k = 0; k < 3; k++) {
    accel[k] = r[k] * g_to_ms2;
    float g = r[4 + k] * lsb_to_rads;
    if (cal_left > 0) cal_sum[k] += g;
    gyro[k] = g - gyro_bias[k];
  }
  if (cal_left > 0 && --cal_left == 0) {
    for (int k = 0; k < 3; k++) gyro_bias[k] = cal_sum[k] / 100.0f;
    flags &= ~F_GYRO_CAL;
    send_line("EVT GYRO_CAL_DONE");
  }
}

// ---------------------------------------------------------------- config
static void config_defaults() {
  memset(&cfg, 0, sizeof cfg);
  cfg.magic = CFG_MAGIC;
  cfg.version = CFG_VERSION;
  const uint8_t mi[4] = DEF_MOTOR_INV;
  const uint8_t ei[4] = DEF_ENC_INV;
  memcpy(cfg.motor_inv, mi, 4);
  memcpy(cfg.enc_inv, ei, 4);
  cfg.g = Gains{DEF_KP, DEF_KI, DEF_KS, DEF_KV, DEF_MAX_RAD_S, DEF_ACCEL};
  cfg.crc = config_crc(cfg);
}

static void config_load() {
  EEPROM.begin(256);
  Config c;
  EEPROM.get(0, c);
  if (config_valid(c)) { cfg = c; flags |= F_CFG_FLASH; }
  else { config_defaults(); flags &= ~F_CFG_FLASH; }
}

static void config_save() {
  cfg.crc = config_crc(cfg);
  EEPROM.put(0, cfg);
  EEPROM.commit();
  flags |= F_CFG_FLASH;
}

static void print_config() {
  sendf("CFG motor_inv %d %d %d %d enc_inv %d %d %d %d", cfg.motor_inv[0], cfg.motor_inv[1],
        cfg.motor_inv[2], cfg.motor_inv[3], cfg.enc_inv[0], cfg.enc_inv[1], cfg.enc_inv[2],
        cfg.enc_inv[3]);
  sendf("CFG kp %.3f ki %.3f ks %.3f kv %.3f max_rad_s %.2f accel %.2f", cfg.g.kp, cfg.g.ki,
        cfg.g.ks, cfg.g.kv, cfg.g.max_rad_s, cfg.g.accel);
}

static void print_info() {
  sendf("INFO amr_drive_pico %s counts_per_rev %.0f wheels FL RL FR RR imu_whoami 0x%02X",
        FW_VERSION, COUNTS_PER_WHEEL_REV, mpu_whoami);
  sendf("INFO state %s flags 0x%04X vbat %.2f vmot %.2f enc_err %lu %lu %lu %lu",
        STATE_NAME[state], flags, vbat, vmot, (unsigned long)enc_err[0],
        (unsigned long)enc_err[1], (unsigned long)enc_err[2], (unsigned long)enc_err[3]);
  print_config();
}

// ---------------------------------------------------------------- state changes
static void send_status() {
  sendf("STS %lu %s %.2f %.2f %.2f %.2f %.2f %.2f 0x%04X %lu", (unsigned long)millis(),
        STATE_NAME[state], vbat, vmot, amps[0], amps[1], amps[2], amps[3], flags,
        (unsigned long)total_enc_err());
}

static void reset_stall_guard() {
  for (int i = 0; i < NUM_WHEELS; i++) { stall_ms[i] = 0; reverse_ms[i] = 0; }
}

static void enter_stop_state(State s, const char *evt) {
  drivers_sleep();
  state = s;
  estop_debounce = 0;
  nfault_low_ms = 0;
  reset_stall_guard();
  vmot_back_reported = false;
  send_line(evt);
  send_status();
}

static void error_rate_limited(const char *msg) {
  if (millis() - last_err_ms < 1000) return;
  last_err_ms = millis();
  send_line(msg);
}

static bool motion_active() {
  for (int i = 0; i < NUM_WHEELS; i++)
    if (ctl[i].target != 0 || ctl[i].ramped != 0 || open_duty[i] != 0) return true;
  return false;
}

// ---------------------------------------------------------------- commands
static void handle_command(const char *line) {
  Cmd c = parse_line(line);
  if (c.op == 0) return;
  int want = expected_args(c.op);
  if (want < 0) { sendf("ERR UNKNOWN %c", c.op); return; }
  if (c.bad || c.nargs != want) { sendf("ERR ARGS %c expects %d", c.op, want); return; }

  switch (c.op) {
    case 'A': {
      if (state == ST_ARMED) { send_line("OK A"); return; }
      update_power();
      if (!vmot_ok_to_arm(vbat, vmot, VMOT_MIN_V, VMOT_ARM_FRAC)) { send_line("ERR NO_VMOT"); return; }
      if (vbat_filt < VBAT_ARM_MIN_V) { send_line("ERR LOW_BATT"); return; }
      drivers_wake();
      if (digitalRead(PIN_NFAULT) == LOW) { drivers_sleep(); send_line("ERR FAULT"); return; }
      state = ST_ARMED;
      estop_debounce = 0;
      nfault_low_ms = 0;
      low_batt_ms = 0;
      reset_stall_guard();
      flags &= ~F_CMD_TIMEOUT;
      last_motion_cmd_ms = millis();
      reset_velocity_history();
      send_line("OK A");
      return;
    }
    case 'D':
      drivers_sleep();
      state = ST_DISARMED;
      send_line("OK D");
      return;
    case 'V': {
      if (state != ST_ARMED) { error_rate_limited("ERR NOT_ARMED"); return; }
      float m = cfg.g.max_rad_s;
      float l = clampf(c.a[0], -m, m), r = clampf(c.a[1], -m, m);
      if (flags & F_OPEN_LOOP) all_outputs_zero();
      ctl[0].target = l; ctl[1].target = l;
      ctl[2].target = r; ctl[3].target = r;
      last_motion_cmd_ms = millis();
      flags &= ~F_CMD_TIMEOUT;
      return;
    }
    case 'P': {
      if (state != ST_ARMED) { error_rate_limited("ERR NOT_ARMED"); return; }
      for (int i = 0; i < NUM_WHEELS; i++) {
        ctl[i].reset();
        open_duty[i] = clampf(c.a[i], -PWM_RANGE, PWM_RANGE);
      }
      flags |= F_OPEN_LOOP;
      last_motion_cmd_ms = millis();
      flags &= ~F_CMD_TIMEOUT;
      return;
    }
    case 'S':
      all_outputs_zero();
      send_line("OK S");
      return;
    case 'R':
      noInterrupts();
      for (int i = 0; i < NUM_WHEELS; i++) { enc_raw[i] = 0; enc_err[i] = 0; }
      interrupts();
      reset_velocity_history();
      send_line("OK R");
      return;
    case 'G':
      if (!(flags & F_IMU_OK)) { send_line("ERR NO_IMU"); return; }
      if (motion_active()) { send_line("ERR BUSY"); return; }
      gyro_cal_start();
      send_line("OK G");
      return;
    case '?':
      print_info();
      return;
    case 'K':
      for (int k = 0; k < 4; k++)
        if (c.a[k] < 0) { send_line("ERR RANGE"); return; }
      cfg.g.kp = c.a[0]; cfg.g.ki = c.a[1]; cfg.g.ks = c.a[2]; cfg.g.kv = c.a[3];
      send_line("OK K");
      return;
    case 'L':
      if (c.a[0] <= 0 || c.a[1] <= 0) { send_line("ERR RANGE"); return; }
      cfg.g.max_rad_s = c.a[0]; cfg.g.accel = c.a[1];
      send_line("OK L");
      return;
    case 'I':
    case 'E': {
      if (state == ST_ARMED) { send_line("ERR ARMED"); return; }
      uint8_t *dst = (c.op == 'I') ? cfg.motor_inv : cfg.enc_inv;
      for (int k = 0; k < 4; k++) dst[k] = c.a[k] != 0 ? 1 : 0;
      reset_velocity_history();
      sendf("OK %c", c.op);
      return;
    }
    case 'W':
      if (state == ST_ARMED) { send_line("ERR ARMED"); return; }
      config_save();
      send_line("OK W");
      return;
    case 'X':
      if (state == ST_ARMED) { send_line("ERR ARMED"); return; }
      config_defaults();
      flags &= ~F_CFG_FLASH;
      send_line("OK X");
      return;
  }
}

static void read_serial() {
  static char buf[72];
  static uint8_t n = 0;
  static bool overflow = false;
  int budget = 256;
  while (Serial.available() > 0 && budget-- > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (overflow) send_line("ERR TOO_LONG");
      else if (n > 0) { buf[n] = 0; handle_command(buf); }
      n = 0;
      overflow = false;
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = ch;
    } else {
      overflow = true;
    }
  }
}

// ---------------------------------------------------------------- control tick (100 Hz)
static void control_tick() {
  const float dt = 1.0f / CONTROL_HZ;
  update_power();

  // velocity from a short count window
  read_counts(counts);
  hist_idx = (hist_idx + 1) % (VEL_WINDOW + 1);
  uint8_t oldest = (hist_idx + 1) % (VEL_WINDOW + 1);
  for (int i = 0; i < NUM_WHEELS; i++) {
    count_hist[i][hist_idx] = counts[i];
    float dc = (float)(counts[i] - count_hist[i][oldest]);
    vel[i] = dc / (VEL_WINDOW * dt) / COUNTS_PER_WHEEL_REV * TWO_PI_F;
  }

  bool nfault = digitalRead(PIN_NFAULT) == LOW;
  if (nfault) flags |= F_NFAULT; else flags &= ~F_NFAULT;

  if (state == ST_ARMED) {
    bool tripped = (flags & F_NO_VMOT) != 0;
    estop_debounce = tripped ? estop_debounce + 1 : 0;
    if (estop_debounce >= ESTOP_DEBOUNCE) { enter_stop_state(ST_ESTOP, "EVT ESTOP"); return; }

    nfault_low_ms = (nfault && !tripped) ? nfault_low_ms + 1000 / CONTROL_HZ : 0;
    if (nfault_low_ms >= NFAULT_TRIP_MS) { enter_stop_state(ST_FAULT, "EVT FAULT"); return; }

    // low-battery cutoff (vbat_filt > VMOT_MIN_V: a battery is actually connected)
    bool low = vbat_filt > VMOT_MIN_V && vbat_filt < VBAT_CUTOFF_V;
    low_batt_ms = low ? low_batt_ms + 1000 / CONTROL_HZ : 0;
    if (low_batt_ms >= BATT_CUTOFF_MS) {
      low_batt_ms = 0;
      enter_stop_state(ST_DISARMED, "EVT BATT_CUTOFF");
      return;
    }

    if (millis() - last_motion_cmd_ms > CMD_TIMEOUT_MS && motion_active()) {
      all_outputs_zero();
      flags |= F_CMD_TIMEOUT;
      send_line("EVT TIMEOUT");
    }

    const uint16_t tick_ms = 1000 / CONTROL_HZ;
    for (int i = 0; i < NUM_WHEELS; i++) {
      bool open_loop = (flags & F_OPEN_LOOP) != 0;
      float d = open_loop
                    ? open_duty[i]
                    : wheel_step(ctl[i], vel[i], dt, cfg.g, vmot, PWM_RANGE, I_TERM_MAX, VMOT_NOMINAL_V);
      // Stall / dead-encoder guard (closed loop only; P mode has no speed target).
      bool stalled = !open_loop && stall_tick(ctl[i].ramped, vel[i], d, STALL_MIN_TARGET,
                                               STALL_SPEED_FRAC, STALL_MIN_DUTY);
      bool reversed = stalled && speed_along(ctl[i].ramped, vel[i]) < -STALL_REVERSE;
      stall_ms[i] = stalled ? stall_ms[i] + tick_ms : 0;
      reverse_ms[i] = reversed ? reverse_ms[i] + tick_ms : 0;
      if (stall_ms[i] >= STALL_MS || reverse_ms[i] >= STALL_REVERSE_MS) {
        char evt[32];
        snprintf(evt, sizeof evt, "EVT STALL %s", WHEEL_NAME[i]);
        enter_stop_state(ST_FAULT, evt);
        return;
      }
      set_motor(i, d);
    }
  } else if ((state == ST_ESTOP || state == ST_FAULT) && !vmot_back_reported &&
             vmot_ok_to_arm(vbat, vmot, VMOT_MIN_V, VMOT_ARM_FRAC)) {
    vmot_back_reported = true;
    send_line("EVT VMOT_OK");  // rail is back; motors stay off until the Pi sends A
  }

  ads_tick();
  imu_tick();
}

// ---------------------------------------------------------------- telemetry
static void send_telemetry() {
  unsigned long t = millis();
  sendf("ENC %lu %ld %ld %ld %ld %.3f %.3f %.3f %.3f", t, (long)counts[0], (long)counts[1],
        (long)counts[2], (long)counts[3], vel[0], vel[1], vel[2], vel[3]);
  if (flags & F_IMU_OK)
    sendf("IMU %lu %.4f %.4f %.4f %.3f %.3f %.3f", t, gyro[0], gyro[1], gyro[2], accel[0],
          accel[1], accel[2]);
  if (state == ST_ARMED)
    sendf("CTL %lu %.2f %.2f %.2f %.2f %.0f %.0f %.0f %.0f", t, ctl[0].ramped, ctl[1].ramped,
          ctl[2].ramped, ctl[3].ramped, duty_out[0], duty_out[1], duty_out[2], duty_out[3]);
}

// ---------------------------------------------------------------- status LED
static void led_update() {
  uint32_t ms = millis();
  bool on;
  switch (state) {
    case ST_ARMED: on = true; break;                                  // solid
    case ST_ESTOP: on = (ms / 125) % 2 == 0; break;                   // fast blink
    case ST_FAULT: { uint32_t p = ms % 1000; on = p < 100 || (p >= 200 && p < 300); break; }  // double
    default: on = (ms % 1000) < 100; break;                           // short blip
  }
  digitalWrite(PIN_LED, on ? HIGH : LOW);
#ifdef LED_BUILTIN
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
#endif
}

// ---------------------------------------------------------------- setup / loop
static uint32_t t_ctrl, t_tel, t_sts;

void setup() {
  // Drivers stay asleep until "A".
  pinMode(PIN_NSLEEP, OUTPUT);
  digitalWrite(PIN_NSLEEP, LOW);
  pinMode(PIN_NFAULT, INPUT);  // external 10k pull-up
  analogWriteFreq(PWM_FREQ_HZ);
  analogWriteRange(PWM_RANGE);
  for (int i = 0; i < NUM_WHEELS; i++) {
    pinMode(PIN_PH[i], OUTPUT);
    digitalWrite(PIN_PH[i], LOW);
    pinMode(PIN_EN[i], OUTPUT);
    analogWrite(PIN_EN[i], 0);
  }
  pinMode(PIN_LED, OUTPUT);
#ifdef LED_BUILTIN
  pinMode(LED_BUILTIN, OUTPUT);
#endif
  analogReadResolution(12);

  Serial.begin(115200);
  config_load();
  encoders_begin();

  Wire.setSDA(PIN_SDA);
  Wire.setSCL(PIN_SCL);
  Wire.begin();
  Wire.setClock(400000);
  Wire.setTimeout(10);
  ads_begin();
  if (mpu_begin()) { flags |= F_IMU_OK; gyro_cal_start(); }

  update_power();
  reset_velocity_history();
  t_ctrl = t_tel = t_sts = micros();
  rp2040.wdt_begin(HW_WDT_MS);
  send_line("EVT BOOT " FW_VERSION);
}

void loop() {
  rp2040.wdt_reset();
  read_serial();

  uint32_t now = micros();
  const uint32_t CTRL_US = 1000000UL / CONTROL_HZ;
  if (now - t_ctrl >= CTRL_US) {
    t_ctrl += CTRL_US;
    if (now - t_ctrl > 5 * CTRL_US) t_ctrl = now;  // don't try to catch up after a stall
    control_tick();
  }
  if (now - t_tel >= 1000000UL / TELEMETRY_HZ) {
    t_tel = now;
    send_telemetry();
  }
  if (now - t_sts >= 1000000UL / STATUS_HZ) {
    t_sts = now;
    send_status();
  }
  led_update();
}
