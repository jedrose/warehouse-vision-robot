#pragma once
#include "../Arduino.h"

inline uint32_t gpio_get_all() {
  uint32_t v = 0;
  for (int p = 0; p < 30; p++)
    if (sim::level[p]) v |= (1u << p);
  return v;
}
