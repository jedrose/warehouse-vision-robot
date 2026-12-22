// Fake I2C bus with a simulated MPU6050 (0x68) and ADS1115 (0x48).
#pragma once
#include "Arduino.h"
#include <vector>

namespace sim {
extern bool mpu_present, ads_present;
extern int16_t mpu_regs_raw[7];   // ax ay az temp gx gy gz
extern float ads_volts[4];        // IPROPI voltage per channel
}

class TwoWire {
 public:
  uint8_t addr = 0;
  std::vector<uint8_t> tx;
  std::vector<uint8_t> rx;
  size_t rx_pos = 0;
  uint8_t mpu_ptr = 0, ads_ptr = 0;
  uint16_t ads_cfg = 0;

  void setSDA(int) {}
  void setSCL(int) {}
  void begin() {}
  void setClock(long) {}
  void setTimeout(long) {}
  void beginTransmission(uint8_t a) { addr = a; tx.clear(); }
  size_t write(uint8_t b) { tx.push_back(b); return 1; }
  bool present(uint8_t a) { return (a == 0x68 && sim::mpu_present) || (a == 0x48 && sim::ads_present); }
  uint8_t endTransmission(bool stop = true) {
    (void)stop;
    if (!present(addr)) return 2;  // address NACK
    if (addr == 0x68 && !tx.empty()) mpu_ptr = tx[0];
    if (addr == 0x48 && !tx.empty()) {
      ads_ptr = tx[0];
      if (ads_ptr == 0x01 && tx.size() == 3) ads_cfg = (uint16_t)((tx[1] << 8) | tx[2]);
    }
    return 0;
  }
  size_t requestFrom(uint8_t a, size_t n) {
    rx.clear();
    rx_pos = 0;
    if (!present(a)) return 0;
    if (a == 0x68) {
      if (mpu_ptr == 0x75) rx.push_back(0x68);
      else if (mpu_ptr == 0x3B)
        for (int k = 0; k < 7; k++) {
          rx.push_back((uint8_t)((uint16_t)sim::mpu_regs_raw[k] >> 8));
          rx.push_back((uint8_t)(sim::mpu_regs_raw[k] & 0xFF));
        }
    } else if (a == 0x48 && ads_ptr == 0x00) {
      int ch = ((ads_cfg >> 12) & 7) - 4;
      float v = (ch >= 0 && ch < 4) ? sim::ads_volts[ch] : 0;
      int32_t raw = (int32_t)lroundf(v / (4.096f / 32768.0f));
      if (raw > 32767) raw = 32767;
      rx.push_back((uint8_t)((raw >> 8) & 0xFF));
      rx.push_back((uint8_t)(raw & 0xFF));
    }
    while (rx.size() < n) rx.push_back(0);
    return n;
  }
  int read() { return rx_pos < rx.size() ? rx[rx_pos++] : -1; }
};
extern TwoWire Wire;
