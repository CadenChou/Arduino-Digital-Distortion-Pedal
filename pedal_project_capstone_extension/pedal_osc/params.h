#pragma once
#include <stdint.h>
#include <stddef.h>

constexpr int MODE_COUNT = 5;  // clean, light, heavy, fuzz, delay
inline int nextModeValue(int current) { return (current + 1) % MODE_COUNT; }

struct Settings {
  int32_t mode;          // 0 clean, 1 light, 2 heavy, 3 fuzz, 4 delay
  float lightGain, lightClip;
  float heavyGain, heavyClip;
  float fuzzDrive, fuzzPos, fuzzNeg, fuzzLevel;
  float outLevel;        // master output level
  int32_t gateEnabled;   // 0/1
  float gateOpen, gateClose;

  int32_t reverbEnabled;
  float reverbWet;
  float reverbSize;
  float reverbDecay;
  
  float cutoffHz;        // digital low-pass cutoff
  float lpfAlpha;        // computed from cutoffHz in settingsFinalize()
};

void settingsDefaults(Settings &s, float sampleRateHz);

// keeps gateClose <= gateOpen and recomputes lpfAlpha. returns true if it
// changed something. don't call from the isr (expf)
bool settingsFinalize(Settings &s, float sampleRateHz);

// one entry per osc param
enum ParamKind { P_FLOAT, P_INT };
struct ParamDef {
  const char *address;   // OSC address, e.g. "/pedal/fuzz/drive"
  ParamKind kind;
  size_t offset;         // offsetof(Settings, field)
  float minV, maxV;      // valid range (inclusive)
};
extern const ParamDef PARAMS[];
extern const size_t NUM_PARAMS;

const ParamDef *findParam(const char *address);

enum SetResult { SET_OK, SET_CLAMPED, SET_BAD_VALUE };
// rejects nan/inf, clamps, rounds ints
SetResult applyParam(Settings &s, const ParamDef *p, float value);
float readParam(const Settings &s, const ParamDef *p);

// double buffer: loop() writes the inactive copy then flips idx_. the isr
// grabs active() once per sample and can't hold onto it between samples
class SettingsStore {
 public:
  void init(const Settings &s) { buf_[0] = s; buf_[1] = s; idx_ = 0; gen_ = 0; }

  const Settings &active() const { return buf_[idx_]; }

  void publish(const Settings &s) {
    uint8_t next = idx_ ^ 1;
    buf_[next] = s;
    __asm__ volatile("" ::: "memory");   // finish the copy before flipping
    idx_ = next;
    gen_ = gen_ + 1;
  }
  uint32_t generation() const { return gen_; }

 private:
  Settings buf_[2];
  volatile uint8_t idx_ = 0;
  volatile uint32_t gen_ = 0;
};
