// Pure logic for the AMR drive firmware: no Arduino calls in here, so it can be
// tested on a PC (see test/sim_main.cpp).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

namespace amr {

// ---------------------------------------------------------------- quadrature
// Index = (previous AB << 2) | current AB, where AB = (A << 1) | B.
// +1 / -1 for a valid step, 0 for no change, 2 for an illegal jump (both bits changed).
static const int8_t QUAD_TABLE[16] = {
    0, -1, +1,  2,
   +1,  0,  2, -1,
   -1,  2,  0, +1,
    2, +1, -1,  0,
};

// ---------------------------------------------------------------- control
struct Gains {
  float kp, ki, ks, kv;   // see config.h
  float max_rad_s;        // command clamp
  float accel;            // rad/s^2 ramp
};

struct WheelCtl {
  float target = 0;   // commanded (clamped) rad/s
  float ramped = 0;   // after the accel ramp
  float integ = 0;    // integral term, duty units
  void reset() { target = 0; ramped = 0; integ = 0; }
};

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// One control step. meas = measured wheel speed (rad/s). Returns duty in -range..range.
static inline float wheel_step(WheelCtl &w, float meas, float dt, const Gains &g, float vmot,
                               float range, float i_max, float vnom) {
  // ramp toward target
  float step = g.accel * dt;
  float d = w.target - w.ramped;
  w.ramped += clampf(d, -step, step);

  if (w.target == 0.0f && fabsf(w.ramped) < 1e-3f) {
    w.ramped = 0;
    w.integ = 0;
    return 0.0f;   // EN low = brake (slow decay) on the DRV8874
  }
  float vscale = vnom / (vmot > 8.0f ? vmot : 8.0f);
  float sgn = w.ramped > 0 ? 1.0f : (w.ramped < 0 ? -1.0f : 0.0f);
  float ff = sgn * (g.ks + g.kv * fabsf(w.ramped)) * vscale;
  float err = w.ramped - meas;
  // Only integrate once the ramp has arrived. While ramping, the wheel always lags a bit
  // (inertia + the 40 ms speed window), and integrating that lag causes overshoot.
  if (w.ramped == w.target)
    w.integ = clampf(w.integ + g.ki * err * dt, -i_max, i_max);
  float out = ff + g.kp * err + w.integ;
  return clampf(out, -range, range);
}

// ---------------------------------------------------------------- stall / dead-encoder guard
// Speed in the commanded direction. Negative = the wheel reads as going the wrong way.
static inline float speed_along(float ramped, float meas) { return ramped > 0 ? meas : -meas; }

// True when this control tick looks like "pushing but not moving": the wheel is told to go
// at least min_target, the motor gets at least min_duty, and the encoder reads under
// frac x target in that direction.
static inline bool stall_tick(float ramped, float meas, float duty, float min_target,
                              float frac, float min_duty) {
  if (fabsf(ramped) < min_target || fabsf(duty) < min_duty) return false;
  return speed_along(ramped, meas) < frac * fabsf(ramped);
}

// ---------------------------------------------------------------- battery
// First-order smoothing of VBAT. A jump up of more than 1 V means a battery was just
// plugged in, so the filter snaps to it instead of creeping up (which would refuse to arm).
static inline float filter_vbat(float filt, float raw, float dt, float tau) {
  if (raw > filt + 1.0f) return raw;
  return filt + (raw - filt) * (dt / (tau + dt));
}

// ---------------------------------------------------------------- motor rail / e-stop
// VBAT is measured upstream of the e-stop, VMOT downstream of it.
static inline bool vmot_tripped(float vbat, float vmot, float vmin, float trip_frac) {
  return vmot < vmin || vmot < trip_frac * vbat;
}
static inline bool vmot_ok_to_arm(float vbat, float vmot, float vmin, float arm_frac) {
  return vmot >= vmin && vmot >= arm_frac * vbat;
}

// ---------------------------------------------------------------- commands
struct Cmd {
  char op = 0;      // 0 = empty line
  int nargs = 0;
  float a[4] = {0, 0, 0, 0};
  bool bad = false; // a token was not a number or there were too many
};

// Parses "X a b c d". Letters are case-insensitive. Returns op = 0 for blank lines.
static inline Cmd parse_line(const char *line) {
  Cmd c;
  while (*line == ' ' || *line == '\t') line++;
  if (!*line) return c;
  c.op = (*line >= 'a' && *line <= 'z') ? (char)(*line - 32) : *line;
  line++;
  while (true) {
    while (*line == ' ' || *line == '\t' || *line == ',') line++;
    if (!*line) break;
    if (c.nargs >= 4) { c.bad = true; break; }
    char *end;
    float v = strtof(line, &end);
    if (end == line || !isfinite(v)) { c.bad = true; break; }
    c.a[c.nargs++] = v;
    line = end;
    if (*line && *line != ' ' && *line != '\t' && *line != ',') { c.bad = true; break; }
  }
  return c;
}

// Expected argument count per command, -1 = unknown command.
static inline int expected_args(char op) {
  switch (op) {
    case 'A': case 'D': case 'S': case 'R': case 'G': case '?': case 'W': case 'X': return 0;
    case 'V': return 2;  // left, right rad/s
    case 'L': return 2;  // max rad/s, accel
    case 'P': case 'K': case 'I': case 'E': return 4;
    default: return -1;
  }
}

// ---------------------------------------------------------------- persisted config
struct Config {
  uint32_t magic;
  uint32_t version;
  uint8_t motor_inv[4];
  uint8_t enc_inv[4];
  Gains g;
  uint32_t crc;
};
static const uint32_t CFG_MAGIC = 0x414D5231;   // "AMR1"
static const uint32_t CFG_VERSION = 1;

static inline uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    c ^= p[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}
static inline uint32_t config_crc(const Config &c) {
  return crc32((const uint8_t *)&c, offsetof(Config, crc));
}
static inline bool config_valid(const Config &c) {
  return c.magic == CFG_MAGIC && c.version == CFG_VERSION && c.crc == config_crc(c) &&
         c.g.max_rad_s > 0 && c.g.accel > 0 && isfinite(c.g.kp) && isfinite(c.g.ki) &&
         isfinite(c.g.ks) && isfinite(c.g.kv);
}

}  // namespace amr
