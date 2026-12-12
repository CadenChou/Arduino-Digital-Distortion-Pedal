#pragma once
#include <stdint.h>

struct TimingStats {
  uint32_t samples;
  uint32_t periodMin, periodMax; uint64_t periodSum;   // between sample starts
  uint32_t durMin, durMax;       uint64_t durSum;      // processing time
  uint32_t lateCount;                                  // periods > 1.5x target
};
