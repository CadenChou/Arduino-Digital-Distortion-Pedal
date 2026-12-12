#pragma once
#include <math.h>
#include "params.h"

// Gate metricss
const float ENV_ATTACK   = 0.10f;
const float ENV_RELEASE  = 0.001f;
const float GATE_ATTACK  = 0.005f;
const float GATE_RELEASE = 0.0005f;

// DELAY: 600 ms at 12 kHz = 7200 samples, stored in a power-of-two ring.
// 8192 * int16_t = 16 KiB. Delay is only active in mode 4.
constexpr int DELAY_SIZE = 8192;
constexpr int DELAY_MASK = DELAY_SIZE - 1;
constexpr int DELAY_SAMPLES = 7200;
constexpr float DELAY_MIX = 0.35f;
constexpr float DELAY_FEEDBACK = 0.40f;
static_assert(DELAY_SAMPLES < DELAY_SIZE, "Delay exceeds buffer");

// REVERB
// Three comb filters
const int COMB1_SIZE = 512;
const int COMB2_SIZE = 512;
const int COMB3_SIZE = 1024;

// Two all-pass diffusion filters
const int AP1_SIZE = 128;
const int AP2_SIZE = 256;

// one-pole smoother so a jump from max ramps instead of clicking
struct Smoother {
  float v;
  inline float step(float target, float k) { v += k * (target - v); return v; }
};

struct DspState {
  int16_t delayBuffer[DELAY_SIZE];
  uint16_t delayWriteIndex;
  uint16_t delayFilled;
  int32_t lastMode;

  float envelope, gateGain, filtered;
  bool gateIsOpen;
  Smoother lightGain, lightClip, heavyGain, heavyClip;
  Smoother fuzzDrive, fuzzPos, fuzzNeg, fuzzLevel, outLevel;
  Smoother reverbWet, reverbSize, reverbDecay;

  int16_t comb1[COMB1_SIZE];
  int16_t comb2[COMB2_SIZE];
  int16_t comb3[COMB3_SIZE];

  int16_t ap1[AP1_SIZE];
  int16_t ap2[AP2_SIZE];

  uint16_t comb1Index, comb2Index, comb3Index;
  uint16_t ap1Index, ap2Index;
};

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// k for a one-pole smoother with time constant timeMs at sample rate fs
inline float smoothingCoeff(float timeMs, float fs) {
  return 1.0f - expf(-1000.0f / (timeMs * fs));
}

inline void dspReset(DspState &d, const Settings &s) {
  d.delayWriteIndex = 0;
  d.delayFilled = 0;
  d.lastMode = s.mode;
  for (int i = 0; i < DELAY_SIZE; ++i) d.delayBuffer[i] = 0;
  d.envelope = 0.0f; d.gateGain = 0.0f; d.filtered = 0.0f; d.gateIsOpen = false;
  d.lightGain.v = s.lightGain; d.lightClip.v = s.lightClip;
  d.heavyGain.v = s.heavyGain; d.heavyClip.v = s.heavyClip;
  d.fuzzDrive.v = s.fuzzDrive; d.fuzzPos.v = s.fuzzPos;
  d.fuzzNeg.v = s.fuzzNeg;     d.fuzzLevel.v = s.fuzzLevel;
  d.outLevel.v = s.outLevel;

  d.reverbWet.v =
      s.reverbEnabled ? s.reverbWet : 0.0f;

  d.reverbSize.v = s.reverbSize;
  d.reverbDecay.v = s.reverbDecay;

  d.comb1Index = 0;
  d.comb2Index = 0;
  d.comb3Index = 0;
  d.ap1Index = 0;
  d.ap2Index = 0;

  for (int i = 0; i < COMB1_SIZE; i++)
      d.comb1[i] = 0;

  for (int i = 0; i < COMB2_SIZE; i++)
      d.comb2[i] = 0;

  for (int i = 0; i < COMB3_SIZE; i++)
      d.comb3[i] = 0;

  for (int i = 0; i < AP1_SIZE; i++)
      d.ap1[i] = 0;

  for (int i = 0; i < AP2_SIZE; i++)
      d.ap2[i] = 0;
}

inline float combProcess(
    int16_t *buffer,
    uint16_t &index,
    int capacity,
    int delaySamples,
    float input,
    float feedback
) {
    const int mask = capacity - 1;

    int readIndex =
        (index - delaySamples) & mask;

    float delayed = buffer[readIndex];

    // Feed the old signal back into the buffer
    float stored = input + feedback * delayed;

    buffer[index] = (int16_t)clampf(
        stored, -2048.0f, 2047.0f
    );

    index = (index + 1) & mask;

    return delayed;
}

inline float allpassProcess(
    int16_t *buffer,
    uint16_t &index,
    int capacity,
    int delaySamples,
    float input
) {
    const int mask = capacity - 1;
    const float g = 0.5f;

    int readIndex =
        (index - delaySamples) & mask;

    float delayed = buffer[readIndex];

    float output = delayed - g * input;

    float stored = input + g * output;

    buffer[index] = (int16_t)clampf(
        stored, -2048.0f, 2047.0f
    );

    index = (index + 1) & mask;

    return output;
}

inline float reverbProcess(
    DspState &d,
    const Settings &s,
    float input,
    float k
) {
    // Smooth the adjustable parameters
    float wet = d.reverbWet.step(
        s.reverbEnabled ? s.reverbWet : 0.0f, k
    );

    float size = d.reverbSize.step(
        s.reverbSize, k
    );

    float decay = d.reverbDecay.step(
        s.reverbDecay, k
    );

    // Room size controls reflection delays
    int delay1 = (int)(197.0f * size);
    int delay2 = (int)(277.0f * size);
    int delay3 = (int)(397.0f * size);

    // Reduce input level to leave feedback headroom
    float excitation = input * 0.5f;

    // Three parallel feedback delays
    float c1 = combProcess(
        d.comb1, d.comb1Index,
        COMB1_SIZE, delay1,
        excitation, decay
    );

    float c2 = combProcess(
        d.comb2, d.comb2Index,
        COMB2_SIZE, delay2,
        excitation, decay
    );

    float c3 = combProcess(
        d.comb3, d.comb3Index,
        COMB3_SIZE, delay3,
        excitation, decay
    );

    // Combine their outputs
    float tail = (c1 + c2 + c3) / 3.0f;

    // Diffuse the reflections
    tail = allpassProcess(
        d.ap1, d.ap1Index,
        AP1_SIZE, 59, tail
    );

    tail = allpassProcess(
        d.ap2, d.ap2Index,
        AP2_SIZE, 101, tail
    );

    // Combine original signal and reverb
    return (1.0f - wet) * input + wet * tail;
}



// Switch-safe echo: reset the logical history when entering a different mode.
// No 16 KiB memset in the audio ISR. Old data cannot be read until the
// active section of the ring has been overwritten with fresh samples.
inline float delayProcess(DspState &d, float input) {
  const uint16_t readIndex = (d.delayWriteIndex - DELAY_SAMPLES) & DELAY_MASK;
  const float delayed = (d.delayFilled >= DELAY_SAMPLES)
      ? (float)d.delayBuffer[readIndex] : 0.0f;
  const float stored = input + DELAY_FEEDBACK * delayed;
  d.delayBuffer[d.delayWriteIndex] = (int16_t)clampf(stored, -2048.0f, 2047.0f);
  d.delayWriteIndex = (d.delayWriteIndex + 1) & DELAY_MASK;
  if (d.delayFilled < DELAY_SAMPLES) ++d.delayFilled;
  return (1.0f - DELAY_MIX) * input + DELAY_MIX * delayed;
}

// x is centered around 0. k = 1 turns smoothing off (click test uses that)
inline float dspProcess(DspState &d, const Settings &s, float x, float k) {
  if (d.lastMode != s.mode) {
    d.lastMode = s.mode;
    d.delayFilled = 0;
    d.delayWriteIndex = 0;
  }
  // step every smoother so they're settled when the mode changes
  const float lg = d.lightGain.step(s.lightGain, k);
  const float lc = d.lightClip.step(s.lightClip, k);
  const float hg = d.heavyGain.step(s.heavyGain, k);
  const float hc = d.heavyClip.step(s.heavyClip, k);
  const float fd = d.fuzzDrive.step(s.fuzzDrive, k);
  const float fp = d.fuzzPos.step(s.fuzzPos, k);
  const float fn = d.fuzzNeg.step(s.fuzzNeg, k);
  const float fl = d.fuzzLevel.step(s.fuzzLevel, k);
  const float ol = d.outLevel.step(s.outLevel, k);

  float y;
  switch (s.mode) {
    case 1: y = clampf(x * lg, -lc, lc); break;
    case 2: y = clampf(x * hg, -hc, hc); break;

    case 3: {
      const float dr = x * fd;
      y = (dr >= 0.0f ? fp * tanhf(dr / fp) : fn * tanhf(dr / fn)) * fl;
      break;
    }
    case 4: y = delayProcess(d, x); break;
    default: y = x; break;
  }

  // noise gate on the dry input. ramps to 1 when disabled so it doesn't click
  const float amp = fabsf(x);
  d.envelope += (amp > d.envelope ? ENV_ATTACK : ENV_RELEASE) * (amp - d.envelope);
  if (!d.gateIsOpen && d.envelope > s.gateOpen)       d.gateIsOpen = true;
  else if (d.gateIsOpen && d.envelope < s.gateClose)  d.gateIsOpen = false;
  
  // Delay tails should remain audible when the guitar falls below the gate.
  const bool pass = !s.gateEnabled || s.mode == 4 || d.gateIsOpen;
  d.gateGain += (pass ? GATE_ATTACK : GATE_RELEASE) * ((pass ? 1.0f : 0.0f) - d.gateGain);
  y *= d.gateGain * ol;

  d.filtered += s.lpfAlpha * (y - d.filtered);
  return reverbProcess(d, s, d.filtered, k);
}
