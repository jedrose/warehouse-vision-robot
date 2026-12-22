// Minimal Arduino-Pico stand-in so the real firmware compiles and runs on a PC
// against a simulated robot (see sim_main.cpp).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <deque>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 3
#define LED_BUILTIN 25

namespace sim {
extern uint64_t now_us;
extern int level[48];
extern int mode[48];
extern int pwm[48];
extern int adc[48];
extern void (*isr[48])();
}

inline unsigned long millis() { return (unsigned long)(sim::now_us / 1000); }
inline unsigned long micros() { return (unsigned long)(uint32_t)sim::now_us; }
inline void delay(unsigned long ms) { sim::now_us += (uint64_t)ms * 1000; }
inline void delayMicroseconds(unsigned int us) { sim::now_us += us; }
inline void pinMode(int p, int m) { sim::mode[p] = m; }
inline void digitalWrite(int p, int v) { sim::level[p] = v ? 1 : 0; }
inline int digitalRead(int p) { return sim::level[p]; }
inline void analogWrite(int p, int v) { sim::pwm[p] = v; }
inline void analogWriteFreq(int) {}
inline void analogWriteRange(int) {}
inline void analogReadResolution(int) {}
inline int analogRead(int p) { return sim::adc[p]; }
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int p, void (*fn)(), int) { sim::isr[p] = fn; }
inline void noInterrupts() {}
inline void interrupts() {}

class SerialStub {
 public:
  std::deque<char> in;
  std::string out;
  void begin(long) {}
  int available() { return (int)in.size(); }
  int read() {
    if (in.empty()) return -1;
    char c = in.front();
    in.pop_front();
    return (unsigned char)c;
  }
  int availableForWrite() { return 4096; }
  size_t write(const char *s, size_t n) { out.append(s, n); return n; }
  size_t write(char c) { out.push_back(c); return 1; }
};
extern SerialStub Serial;

struct RP2040Stub {
  int wdt_ms = 0;
  uint64_t last_reset = 0;
  void wdt_begin(int ms) { wdt_ms = ms; last_reset = sim::now_us; }
  void wdt_reset() { last_reset = sim::now_us; }
};
extern RP2040Stub rp2040;
