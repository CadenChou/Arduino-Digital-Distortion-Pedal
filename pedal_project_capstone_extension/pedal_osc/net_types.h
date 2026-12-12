#pragma once
#include <stdint.h>

// messages from one loop() pass. settings go straight into working, everything
// else waits for finishBatch() so a burst of knob updates is one publish
struct Batch {
  bool dirty;            // working changed -> publish once
  bool dump;             // someone asked for all params
  bool stats;            // someone asked for /pedal/stats
  uint32_t echoMask;     // bit i set -> send PARAMS[i] back 
  uint32_t startUs;      // when the first message of the batch arrived
  int8_t presetSaved;    // slot saved this batch, or -1
  int8_t presetLoaded;   // slot loaded this batch, or -1
  int8_t presetError;    // slot that failed this batch, or -1
  bool ping;             // latency probe received this batch
  int32_t pingSeq;
  uint32_t pingRecvUs;   // when parsePacket() returned the ping
};

// timing for blocking wifi module calls
struct CallTimer {
  uint32_t count, sumUs, maxUs;
  void add(uint32_t us) { count++; sumUs += us; if (us > maxUs) maxUs = us; }
  void reset() { count = sumUs = maxUs = 0; }
  float avg() const { return count ? (float)sumUs / count : 0.0f; }
};
