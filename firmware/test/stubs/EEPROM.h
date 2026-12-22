#pragma once
#include "Arduino.h"

struct EEPROMStub {
  uint8_t mem[4096];
  int commits = 0;
  EEPROMStub() { memset(mem, 0xFF, sizeof mem); }
  void begin(int) {}
  template <typename T> void get(int a, T &v) { memcpy(&v, mem + a, sizeof(T)); }
  template <typename T> void put(int a, const T &v) { memcpy(mem + a, &v, sizeof(T)); }
  bool commit() { commits++; return true; }
};
extern EEPROMStub EEPROM;
