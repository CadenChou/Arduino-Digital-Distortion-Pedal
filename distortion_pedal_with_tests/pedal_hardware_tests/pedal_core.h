#ifndef PEDAL_CORE_H
#define PEDAL_CORE_H

// Hardware-independent control and DSP routines shared by the Arduino sketch
// and host-side unit tests. All sample amplitudes are centered around zero.
#include <stdint.h>
#include <math.h>

namespace Pedal {

constexpr int MIDPOINT = 2048;
constexpr uint32_t SAMPLE_PERIOD_US = 83;
constexpr uint32_t DEBOUNCE_MS = 200;
constexpr uint8_t MODE_COUNT = 4;

struct Config {
  float cutoffHz = 4000.0f;
  bool noiseGateEnabled = true;
  float gateOpenThreshold = 65.0f;
  float gateCloseThreshold = 50.0f;
  float envelopeAttack = 0.10f;
  float envelopeRelease = 0.001f;
  float gateAttack = 0.005f;
  float gateRelease = 0.0005f;
  float fuzzDrive = 50.0f;
  float fuzzPositiveLimit = 700.0f;
  float fuzzNegativeLimit = 500.0f;
  float fuzzLevel = 0.7f;
};

struct ControlState {
  uint8_t mode = 0;                  // S0 CLEAN, S1 LIGHT, S2 HEAVY, S3 FUZZ
  uint32_t lastPress = 0;           // Time of most recent accepted press
};

// ESM update. Inputs: pending button event and current millis timestamp.
// Side effects: updates state.mode and state.lastPress only on valid press.
// Returns true if a transition took place, false otherwise.
inline bool updateControl(ControlState &state, bool buttonPressed, uint32_t currentTimeMs) {
  if (!buttonPressed || (uint32_t)(currentTimeMs - state.lastPress) < DEBOUNCE_MS) {
    // S0->S0, S1->S1, S2->S2, S3->S3: no valid press.
    return false;
  }
  // S0->S1, S1->S2, S2->S3, S3->S0: valid press.
  state.mode = (uint8_t)((state.mode + 1u) % MODE_COUNT);
  state.lastPress = currentTimeMs;
  return true;
}

inline float clampFloat(float x, float low, float high) {
  return (x < low) ? low : (x > high ? high : x);
}

inline float fuzzEffect(float input, const Config &config) {
  float driven = input * config.fuzzDrive;
  float saturated = (driven >= 0.0f)
    ? config.fuzzPositiveLimit * tanhf(driven / config.fuzzPositiveLimit)
    : config.fuzzNegativeLimit * tanhf(driven / config.fuzzNegativeLimit);
  return saturated * config.fuzzLevel;
}

// Effect-only stage; no filter/gate state is modified.
inline float applyEffect(float centered, uint8_t mode, const Config &config) {
  switch (mode) {
    case 0: return centered;
    case 1: return clampFloat(centered * 4.0f, -900.0f, 900.0f);
    case 2: return clampFloat(centered * 8.0f, -600.0f, 600.0f);
    case 3: return fuzzEffect(centered, config);
    default: return centered;
  }
}

struct AudioState {
  float envelope = 0.0f;
  float gateGain = 0.0f;
  bool gateOpen = false;
  float filtered = 0.0f;
};

// One-pole LPF alpha, using the exact equation from the original sketch.
inline float computeAlpha(float cutoffHz, uint32_t periodUs = SAMPLE_PERIOD_US) {
  float sampleRate = 1000000.0f / (float)periodUs;
  return 1.0f - expf(-2.0f * 3.14159265358979323846f * cutoffHz / sampleRate);
}

// Advance one sample through mode-specific effect, optional gate and LPF.
// Inputs: raw 12-bit sample, control state, configuration, precomputed alpha.
// Output: DAC-safe value 0..4095. Side effects: updates audio filter/gate state.
inline int processSample(int adcSample, const ControlState &control,
                         AudioState &state, const Config &config, float alpha) {
  float centered = (float)adcSample - MIDPOINT;
  float processed = applyEffect(centered, control.mode, config);

  if (config.noiseGateEnabled) {
    float amplitude = fabsf(centered);
    float envelopeRate = (amplitude > state.envelope)
      ? config.envelopeAttack : config.envelopeRelease;
    state.envelope += envelopeRate * (amplitude - state.envelope);

    if (!state.gateOpen && state.envelope > config.gateOpenThreshold)
      state.gateOpen = true;
    else if (state.gateOpen && state.envelope < config.gateCloseThreshold)
      state.gateOpen = false;

    float targetGain = state.gateOpen ? 1.0f : 0.0f;
    float smoothingRate = state.gateOpen ? config.gateAttack : config.gateRelease;
    state.gateGain += smoothingRate * (targetGain - state.gateGain);
    processed *= state.gateGain;
  }

  state.filtered += alpha * (processed - state.filtered);
  int output = (int)(MIDPOINT + state.filtered);
  if (output < 0) output = 0;
  else if (output > 4095) output = 4095;
  return output;
}

} // namespace Pedal
#endif // PEDAL_CORE_H
