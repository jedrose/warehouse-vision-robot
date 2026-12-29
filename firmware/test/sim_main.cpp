// Runs the real firmware (amr_drive_pico.ino) against a simulated robot:
// 4 DC motors with encoders, DRV8874 behaviour (sleep, brake, 2.49 A current limit),
// battery + e-stop on the motor rail, MPU6050 and ADS1115 on I2C.
#include "Arduino.h"
#include "Wire.h"
#include "EEPROM.h"
#include <vector>
#include <functional>

namespace sim {
uint64_t now_us = 0;
int level[48], mode[48], pwm[48], adc[48];
void (*isr[48])() = {nullptr};
bool mpu_present = true, ads_present = true;
int16_t mpu_regs_raw[7] = {0, 0, 16384, 0, 0, 0, 0};
float ads_volts[4] = {0, 0, 0, 0};
}
SerialStub Serial;
RP2040Stub rp2040;
TwoWire Wire;
EEPROMStub EEPROM;

#include "../amr_drive_pico/amr_drive_pico.ino"

// ------------------------------------------------------------------ robot model
struct Wheel {
  double w = 0;        // rad/s, robot-forward positive
  double ang = 0;      // rad
  long enc_pos = 0;    // raw encoder position (counts, in sensor direction)
  int seq = 0;         // index into the quadrature sequence
  double i = 0;        // motor current (A)
};
static Wheel wh[4];
// Physical wiring: right-side motors and encoders are mirrored (matches DEF_*_INV).
static int PHYS_MOTOR_DIR[4] = {+1, +1, -1, -1};
static const int PHYS_ENC_DIR[4] = {+1, +1, -1, -1};
static const int SEQ[4] = {0b00, 0b10, 0b11, 0b01};   // A leads B for +1

// Faults to inject: a dead encoder B channel (cracked wire), or a jammed wheel.
static bool enc_b_dead[4] = {false, false, false, false};
static bool jammed[4] = {false, false, false, false};

static double vbat_true = 12.3;
static bool estop_closed = true;
static bool battery_connected = true;
static double vmot_true = 12.3;

// XR520Y-ish, referred to the wheel: 37.7 rad/s no-load at 12 V, 3.2 A stall.
static const double R = 3.75, KE = 0.288, KT = 0.288, J = 0.004, B = 0.002, TC = 0.05;
static const double ITRIP = 2.49;

static void set_adc(int pin, double volts) {
  double v = volts * DIVIDER_RATIO;
  int raw = (int)lround(v / ADC_VREF * ADC_MAX);
  sim::adc[pin] = raw < 0 ? 0 : (raw > 4095 ? 4095 : raw);
}

static void physics_step(double dt) {
  double vb = battery_connected ? vbat_true : 0.0;
  bool awake = sim::level[PIN_NSLEEP] == 1;
  double total_i = 0;
  for (int k = 0; k < 4; k++) total_i += fabs(wh[k].i);
  if (estop_closed && battery_connected) vmot_true = vb;
  else {
    double tau = total_i > 0.05 ? 0.02 : 0.6;   // bulk caps drain via LED/divider or motors
    vmot_true *= exp(-dt / tau);
  }
  bool uvlo = vmot_true < 4.5;
  // nFAULT: open-drain, low on driver undervoltage while awake
  sim::level[PIN_NFAULT] = (awake && uvlo) ? 0 : 1;

  for (int k = 0; k < 4; k++) {
    Wheel &w = wh[k];
    double torque_drive = 0;
    if (awake && !uvlo) {
      double duty = sim::pwm[PIN_EN[k]] / 1000.0;
      double dir = (sim::level[PIN_PH[k]] ? 1.0 : -1.0) * PHYS_MOTOR_DIR[k];
      double V = duty * vmot_true * dir;   // EN low = both low-side on = brake (V = 0)
      double ii = (V - KE * w.w) / R;
      if (ii > ITRIP) ii = ITRIP;
      if (ii < -ITRIP) ii = -ITRIP;
      w.i = ii;
      torque_drive = KT * ii;
    } else {
      w.i = 0;   // asleep or UVLO: outputs Hi-Z, motor coasts
    }
    if (jammed[k]) { w.w = 0; continue; }
    double fric = B * w.w;
    double net = torque_drive - fric;
    if (fabs(w.w) < 1e-3 && fabs(net) <= TC) { w.w = 0; }
    else {
      net -= (w.w > 0 ? TC : (w.w < 0 ? -TC : (net > 0 ? TC : -TC)));
      double nw = w.w + net / J * dt;
      if ((w.w > 0 && nw < 0) || (w.w < 0 && nw > 0)) nw = 0;
      w.w = nw;
    }
    w.ang += w.w * dt;
    // encoder edges
    long target = (long)floor(w.ang / (2 * M_PI) * COUNTS_PER_WHEEL_REV) * PHYS_ENC_DIR[k];
    while (w.enc_pos != target) {
      int step = target > w.enc_pos ? 1 : -1;
      int old = SEQ[w.seq];
      w.seq = (w.seq + step + 4) % 4;
      w.enc_pos += step;
      int nw = SEQ[w.seq];
      sim::level[PIN_ENC_A[k]] = (nw >> 1) & 1;
      sim::level[PIN_ENC_B[k]] = enc_b_dead[k] ? 0 : (nw & 1);
      int changed_pin = ((old ^ nw) & 2) ? PIN_ENC_A[k] : PIN_ENC_B[k];
      if (enc_b_dead[k] && changed_pin == PIN_ENC_B[k]) continue;   // dead wire: no edge
      if (sim::isr[changed_pin]) sim::isr[changed_pin]();
    }
    sim::ads_volts[k] = (float)(fabs(w.i) * (sim::pwm[PIN_EN[k]] / 1000.0) * IPROPI_V_PER_A);
  }
  set_adc(PIN_VBAT, vb);
  set_adc(PIN_VMOT, vmot_true);
}

// ------------------------------------------------------------------ harness
struct Line { double t; std::string s; };
static std::vector<Line> lines;
static size_t out_pos = 0;
static const double DT = 50e-6;
static int fails = 0, passes = 0;
static uint64_t max_wdt_gap = 0;

#define CHECK(cond, msg)                                                          \
  do {                                                                            \
    if (cond) { passes++; printf("  PASS  %s\n", msg); }                          \
    else { fails++; printf("  FAIL  %s\n", msg); }                                \
  } while (0)

static double tnow() { return sim::now_us / 1e6; }

static void collect() {
  size_t nl;
  while ((nl = Serial.out.find('\n', out_pos)) != std::string::npos) {
    lines.push_back({tnow(), Serial.out.substr(out_pos, nl - out_pos)});
    out_pos = nl + 1;
  }
}

static void send(const char *cmd) {
  for (const char *p = cmd; *p; p++) Serial.in.push_back(*p);
  Serial.in.push_back('\n');
}

static void run(double secs, std::function<void(double)> each = nullptr) {
  double end = tnow() + secs;
  while (tnow() < end) {
    physics_step(DT);
    loop();
    sim::now_us += (uint64_t)(DT * 1e6);
    uint64_t gap = sim::now_us - rp2040.last_reset;
    if (gap > max_wdt_gap) max_wdt_gap = gap;
    collect();
    if (each) each(tnow());
  }
}

// Sends "V l r" every 100 ms while running.
static void drive(double l, double r, double secs) {
  char cmd[64];
  snprintf(cmd, sizeof cmd, "V %.3f %.3f", l, r);
  double next = tnow();
  run(secs, [&](double t) {
    if (t >= next) { send(cmd); next = t + 0.1; }
  });
}

static bool saw(const std::string &s, double after = 0) {
  for (auto &l : lines)
    if (l.t >= after && l.s.rfind(s, 0) == 0) return true;
  return false;
}
static double first_time(const std::string &s, double after = 0) {
  for (auto &l : lines)
    if (l.t >= after && l.s.rfind(s, 0) == 0) return l.t;
  return -1;
}
static std::string last_line(const std::string &prefix) {
  for (size_t i = lines.size(); i-- > 0;)
    if (lines[i].s.rfind(prefix, 0) == 0) return lines[i].s;
  return "";
}
static bool all_near(double target, double tol) {
  for (int k = 0; k < 4; k++)
    if (fabs(wh[k].w - target) > tol) return false;
  return true;
}
static void print_wheels(const char *tag) {
  printf("    %s  w = %.2f %.2f %.2f %.2f rad/s   i = %.2f %.2f %.2f %.2f A\n", tag, wh[0].w, wh[1].w,
         wh[2].w, wh[3].w, wh[0].i, wh[1].i, wh[2].i, wh[3].i);
}

// ------------------------------------------------------------------ logic unit tests
static void logic_tests() {
  printf("\n[logic] parser, quadrature table, config CRC\n");
  Cmd c = parse_line("V 1.5 -2");
  CHECK(c.op == 'V' && c.nargs == 2 && fabsf(c.a[0] - 1.5f) < 1e-6 && fabsf(c.a[1] + 2) < 1e-6 && !c.bad,
        "parse 'V 1.5 -2'");
  c = parse_line("  p 100,200, -300 0 ");
  CHECK(c.op == 'P' && c.nargs == 4 && c.a[2] == -300 && !c.bad, "parse lowercase + commas");
  c = parse_line("V 1x 2");
  CHECK(c.bad, "reject '1x'");
  c = parse_line("K 1 2 3 4 5");
  CHECK(c.bad, "reject 5 args");
  c = parse_line("V nan 1");
  CHECK(c.bad, "reject nan");
  CHECK(parse_line("   ").op == 0, "blank line ignored");
  CHECK(expected_args('?') == 0 && expected_args('V') == 2 && expected_args('Z') == -1, "arg counts");
  int sum_fwd = 0, illegal = 0;
  for (int k = 0; k < 4; k++) sum_fwd += QUAD_TABLE[(SEQ[k] << 2) | SEQ[(k + 1) % 4]];
  for (int p = 0; p < 4; p++) if (QUAD_TABLE[(p << 2) | (p ^ 3)] == 2) illegal++;
  CHECK(sum_fwd == 4, "quadrature: one full forward cycle = +4");
  CHECK(illegal == 4, "quadrature: both-bits jumps flagged illegal");
  Config k; memset(&k, 0, sizeof k);
  k.magic = CFG_MAGIC; k.version = CFG_VERSION; k.g = Gains{1, 2, 3, 4, 5, 6};
  k.crc = config_crc(k);
  CHECK(config_valid(k), "config CRC valid");
  k.g.kp = 9;
  CHECK(!config_valid(k), "config CRC catches a change");
  CHECK(!stall_tick(3, 3, 150, 0.3f, 0.25f, 200), "stall guard: normal driving is fine");
  CHECK(stall_tick(3, 0, 600, 0.3f, 0.25f, 200), "stall guard: pushing hard, reading 0");
  CHECK(stall_tick(-3, 2, -600, 0.3f, 0.25f, 200), "stall guard: reading the wrong way counts");
  CHECK(!stall_tick(0.2f, 0, 600, 0.3f, 0.25f, 200), "stall guard: ignores tiny targets");
  CHECK(!stall_tick(3, 0, 100, 0.3f, 0.25f, 200), "stall guard: ignores low duty");
}

// ------------------------------------------------------------------ scenario
#ifndef PTY_MODE
int main() {
  logic_tests();

  // power-on: battery connected, e-stop closed, IMU has a +50 LSB gyro-z bias
  for (int p = 0; p < 48; p++) sim::level[p] = 0;
  sim::level[PIN_NFAULT] = 1;
  sim::mpu_regs_raw[6] = 50;
  physics_step(DT);
  setup();
  sim::level[PIN_NFAULT] = 1;
  run(1.5);

  printf("\n[boot]\n");
  CHECK(saw("EVT BOOT"), "boot event");
  CHECK(last_line("STS").find("DISARMED") != std::string::npos, "starts DISARMED");
  CHECK(sim::level[PIN_NSLEEP] == 0, "drivers asleep after boot");
  CHECK(saw("EVT GYRO_CAL_DONE"), "gyro bias calibrated at boot");
  {
    std::string imu = last_line("IMU");
    float gx, gy, gz; unsigned long t;
    sscanf(imu.c_str(), "IMU %lu %f %f %f", &t, &gx, &gy, &gz);
    CHECK(fabsf(gz) < 0.002f, "gyro z reads ~0 after bias removal");
  }

  printf("\n[arm rules]\n");
  double t0 = tnow();
  drive(5, 5, 0.3);
  CHECK(saw("ERR NOT_ARMED", t0), "V before arming is refused");
  CHECK(all_near(0, 0.01), "wheels did not move");
  battery_connected = false;
  run(1.0);
  t0 = tnow();
  send("A");
  run(0.05);
  CHECK(saw("ERR NO_VMOT", t0), "A refused with no battery");
  battery_connected = true;
  run(0.2);
  t0 = tnow();
  send("A");
  run(0.05);
  CHECK(saw("OK A", t0), "A accepted with battery");
  CHECK(sim::level[PIN_NSLEEP] == 1, "drivers awake");

  printf("\n[velocity control]\n");
  if (getenv("KG")) { send((std::string("K ") + getenv("KG")).c_str()); run(0.02); }
  t0 = tnow();
  double t90 = -1, peak = 0;
  {
    char cmd[] = "V 5 5";
    double next = tnow();
    run(2.0, [&](double t) {
      if (t >= next) { send(cmd); next = t + 0.1; }
      if (t90 < 0 && wh[0].w >= 4.5) t90 = t - t0;
      if (wh[0].w > peak) peak = wh[0].w;
    });
  }
  print_wheels("V 5 5 ");
  printf("    rise to 90%%: %.0f ms, overshoot: %.1f%%\n", t90 * 1000, (peak / 5 - 1) * 100);
  CHECK(all_near(5, 0.25), "all 4 wheels hold 5 rad/s (+/-5%)");
  CHECK(t90 > 0 && t90 < 0.4, "reaches 90% in under 400 ms");
  CHECK(peak < 5.5, "overshoot under 10%");
  {
    std::string enc = last_line("ENC");
    long c[4]; float v[4]; unsigned long t;
    sscanf(enc.c_str(), "ENC %lu %ld %ld %ld %ld %f %f %f %f", &t, &c[0], &c[1], &c[2], &c[3], &v[0], &v[1], &v[2], &v[3]);
    bool pos = c[0] > 0 && c[1] > 0 && c[2] > 0 && c[3] > 0;
    CHECK(pos, "reported counts positive on all wheels driving forward (right side un-mirrored)");
    bool vok = true;
    for (int k = 0; k < 4; k++) if (fabsf(v[k] - 5) > 0.4f) vok = false;
    CHECK(vok, "reported wheel speeds ~5 rad/s");
    double expect = wh[0].ang / (2 * M_PI) * COUNTS_PER_WHEEL_REV;
    CHECK(fabs(c[0] - expect) < 30, "FL count matches wheel angle (1320/rev)");
  }
  {
    std::string sts = last_line("STS");
    float vb, vm, a0; unsigned long t; char st[16];
    sscanf(sts.c_str(), "STS %lu %15s %f %f %f", &t, st, &vb, &vm, &a0);
    CHECK(fabsf(vb - 12.3f) < 0.1f && fabsf(vm - 12.3f) < 0.1f, "VBAT/VMOT read 12.3 V");
    CHECK(a0 > 0.02f && a0 < 1.0f, "FL current reading plausible");
  }

  drive(0.5, 0.5, 2.0);
  print_wheels("V 0.5 ");
  CHECK(all_near(0.5, 0.08), "slow speed 0.5 rad/s (3 cm/s) holds");
  drive(-5, 5, 2.0);
  print_wheels("V -5 5");
  CHECK(fabs(wh[0].w + 5) < 0.3 && fabs(wh[1].w + 5) < 0.3 && fabs(wh[2].w - 5) < 0.3 && fabs(wh[3].w - 5) < 0.3,
        "spin in place: left -5, right +5");
  drive(30, 30, 2.0);
  print_wheels("V 30  ");
  CHECK(all_near(20, 1.0), "command clamped to max 20 rad/s");

  printf("\n[command watchdog]\n");
  drive(5, 5, 1.0);
  t0 = tnow();
  run(1.5);
  double tto = first_time("EVT TIMEOUT", t0);
  printf("    EVT TIMEOUT %.0f ms after last command window\n", (tto - t0) * 1000);
  CHECK(tto > 0 && tto - t0 < 0.65, "timeout fires ~500 ms after commands stop");
  CHECK(all_near(0, 0.05), "wheels stopped after timeout");
  CHECK(last_line("STS").find("ARMED") != std::string::npos, "still armed (Pi can resume)");
  drive(5, 5, 1.0);
  CHECK(all_near(5, 0.3), "resumes when V commands return");

  printf("\n[e-stop latch]\n");
  estop_closed = false;
  t0 = tnow();
  double t_es = -1;
  {
    char cmd[] = "V 5 5";
    double next = tnow();
    run(1.0, [&](double t) { if (t >= next) { send(cmd); next = t + 0.1; } });   // Pi keeps commanding
  }
  t_es = first_time("EVT ESTOP", t0);
  printf("    EVT ESTOP after %.0f ms\n", (t_es - t0) * 1000);
  CHECK(t_es > 0 && t_es - t0 < 0.05, "e-stop detected within 50 ms");
  CHECK(sim::level[PIN_NSLEEP] == 0, "drivers put to sleep");
  CHECK(last_line("STS").find("ESTOP") != std::string::npos, "state ESTOP");
  run(2.0);
  print_wheels("pressed");
  CHECK(all_near(0, 0.05), "robot coasted to a stop");

  estop_closed = true;    // twist the button back out, Pi still spamming V
  t0 = tnow();
  {
    char cmd[] = "V 5 5";
    double next = tnow();
    run(2.0, [&](double t) { if (t >= next) { send(cmd); next = t + 0.1; } });
  }
  CHECK(saw("EVT VMOT_OK", t0), "reports rail is back");
  CHECK(last_line("STS").find("ESTOP") != std::string::npos, "still latched in ESTOP");
  CHECK(sim::level[PIN_NSLEEP] == 0 && all_near(0, 0.01), "released button does NOT restart motors");
  CHECK(saw("ERR NOT_ARMED", t0), "V commands refused while latched");
  t0 = tnow();
  send("A");
  run(0.05);
  CHECK(saw("OK A", t0), "re-arm with A");
  drive(5, 5, 1.0);
  CHECK(all_near(5, 0.3), "drives again after re-arm");

  printf("\n[stall guard]\n");
  CHECK(!saw("EVT STALL"), "no false STALL in all the normal driving above");
  drive(20, 20, 1.5);
  t0 = tnow();
  drive(-20, -20, 3.0);
  print_wheels("rev 20");
  CHECK(!saw("EVT STALL", t0) && all_near(-20, 1.0), "full-speed reversal does not trip it");
  drive(0, 0, 1.0);

  enc_b_dead[1] = true;            // RL encoder B wire cracked
  t0 = tnow();
  drive(3, 3, 3.0);
  double t_st = first_time("EVT STALL RL", t0);
  printf("    dead RL encoder: EVT STALL RL after %.0f ms\n", (t_st - t0) * 1000);
  CHECK(t_st > 0 && t_st - t0 < 1.5, "dead encoder caught in under 1.5 s");
  CHECK(last_line("STS").find("FAULT") != std::string::npos && sim::level[PIN_NSLEEP] == 0,
        "FAULT, drivers asleep");
  run(2.0);
  CHECK(all_near(0, 0.05), "all wheels stopped");
  enc_b_dead[1] = false;
  run(0.2);
  send("A");
  run(0.05);
  drive(3, 3, 1.5);
  CHECK(all_near(3, 0.3) && last_line("STS").find("ARMED") != std::string::npos, "fixed + re-armed: drives again");

  enc_b_dead[0] = true;            // slow command with a dead encoder still gets caught
  t0 = tnow();
  drive(0.5, 0.5, 6.0);
  t_st = first_time("EVT STALL FL", t0);
  printf("    dead FL encoder at 0.5 rad/s: caught after %.0f ms\n", (t_st - t0) * 1000);
  CHECK(t_st > 0 && t_st - t0 < 5.0, "dead encoder at a slow command caught in under 5 s");
  enc_b_dead[0] = false;

  send("D");
  run(0.1);
  send("E 0 1 1 1");               // RL enc_inv wrong -> the old runaway
  run(0.05);
  send("A");
  run(0.05);
  t0 = tnow();
  drive(3, 3, 2.0);
  t_st = first_time("EVT STALL RL", t0);
  printf("    wrong RL enc_inv: caught after %.0f ms\n", (t_st - t0) * 1000);
  CHECK(t_st > 0 && t_st - t0 < 0.6, "runaway (wrong enc_inv) caught in under 600 ms");
  send("D");
  run(0.1);
  send("E 0 0 1 1");
  run(0.05);

  send("A");
  run(0.05);
  jammed[3] = true;                // RR wheel jammed against something
  t0 = tnow();
  drive(3, 3, 3.0);
  t_st = first_time("EVT STALL RR", t0);
  printf("    jammed RR: caught after %.0f ms\n", (t_st - t0) * 1000);
  CHECK(t_st > 0 && t_st - t0 < 1.5, "jammed wheel caught");
  jammed[3] = false;
  run(0.2);
  send("A");
  run(0.05);
  drive(5, 5, 1.0);
  CHECK(all_near(5, 0.3), "drives again after re-arm");

  printf("\n[battery cutoff]\n");
  t0 = tnow();
  {
    char cmd[] = "V 3 3";
    double next = tnow();
    run(6.0, [&](double t) {
      if (t >= next) { send(cmd); next = t + 0.1; }
      vbat_true = (t - t0 > 1.0 && t - t0 < 1.5) ? 9.0 : 12.3;   // 0.5 s sag when the motors start
    });
  }
  CHECK(!saw("EVT BATT_CUTOFF", t0) && all_near(3, 0.3), "a short sag to 9.0 V does not cut off");
  vbat_true = 9.4;                  // battery really is flat
  t0 = tnow();
  drive(3, 3, 13.0);
  double t_bc = first_time("EVT BATT_CUTOFF", t0);
  printf("    9.4 V battery: EVT BATT_CUTOFF after %.1f s\n", t_bc - t0);
  CHECK(t_bc > 0, "flat battery cuts the motors off");
  CHECK(last_line("STS").find("DISARMED") != std::string::npos && sim::level[PIN_NSLEEP] == 0,
        "DISARMED, drivers asleep");
  CHECK(last_line("STS").find("0x") != std::string::npos &&
        (strtol(last_line("STS").substr(last_line("STS").find("0x")).c_str(), nullptr, 16) & 0x2),
        "LOW_BATT flag set");
  run(1.0);
  CHECK(all_near(0, 0.05), "wheels stopped");
  t0 = tnow();
  send("A");
  run(0.05);
  CHECK(saw("ERR LOW_BATT", t0), "won't arm on a flat battery");
  vbat_true = 12.3;                 // swapped in a charged battery
  run(0.2);
  t0 = tnow();
  send("A");
  run(0.05);
  CHECK(saw("OK A", t0), "arms right away on a charged battery");
  drive(3, 3, 1.0);
  CHECK(all_near(3, 0.3), "drives again");

  printf("\n[open loop + config]\n");
  send("S");
  run(1.0);
  t0 = tnow();
  {
    double next = tnow();
    run(1.0, [&](double t) { if (t >= next) { send("P 300 0 0 0"); next = t + 0.1; } });
  }
  print_wheels("P 300 ");
  CHECK(wh[0].w > 3 && fabs(wh[1].w) < 0.05 && fabs(wh[2].w) < 0.05 && fabs(wh[3].w) < 0.05,
        "P moves only FL");
  t0 = tnow();
  send("I 0 0 0 0");
  run(0.02);
  CHECK(saw("ERR ARMED", t0), "direction flags locked while armed");
  send("D");
  run(0.5);
  CHECK(last_line("STS").find("DISARMED") != std::string::npos && sim::level[PIN_NSLEEP] == 0, "D disarms");
  t0 = tnow();
  send("K 30 120 55 26");
  send("W");
  run(0.05);
  CHECK(saw("OK K", t0) && saw("OK W", t0) && EEPROM.commits == 1, "gains set and saved to flash");
  Config loaded;
  EEPROM.get(0, loaded);
  CHECK(config_valid(loaded) && loaded.g.kp == 30 && loaded.motor_inv[2] == 1, "saved config reads back");
  t0 = tnow();
  send("Q");
  send("V 1");
  send("?");
  run(0.05);
  CHECK(saw("ERR UNKNOWN Q", t0) && saw("ERR ARGS V", t0) && saw("CFG kp 30.000", t0), "errors + ? dump");

  printf("\n[IMU]\n");
  sim::mpu_regs_raw[6] = 50 + 655;   // +10 deg/s about z
  run(0.1);
  {
    std::string imu = last_line("IMU");
    float gx, gy, gz; unsigned long t;
    sscanf(imu.c_str(), "IMU %lu %f %f %f", &t, &gx, &gy, &gz);
    printf("    gz = %.4f rad/s (expect 0.1745)\n", gz);
    CHECK(fabsf(gz - 0.1745f) < 0.002f, "gyro z scaled to rad/s");
  }
  sim::mpu_present = false;
  run(0.1);
  CHECK(last_line("STS").find("DISARMED") != std::string::npos, "unplugged IMU doesn't crash anything");
  sim::mpu_present = true;
  run(1.5);
  CHECK(saw("IMU", tnow() - 0.2), "IMU comes back after re-plug");

  printf("\n[timing]\n");
  printf("    longest gap between watchdog feeds: %.1f ms (limit %d ms)\n", max_wdt_gap / 1000.0, HW_WDT_MS);
  CHECK(max_wdt_gap < 50000, "hardware watchdog always fed well inside 500 ms");

  printf("\n%d passed, %d failed\n", passes, fails);
  return fails ? 1 : 0;
}
#endif
