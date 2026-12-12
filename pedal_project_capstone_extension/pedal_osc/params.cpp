#include "params.h"
#include <math.h>
#include <string.h>

#define OFF(field) offsetof(Settings, field)

// ranges keep everything finite. cutoff stays under nyquist (which is 6k)
const ParamDef PARAMS[] = {
  {"/pedal/mode",       P_INT,   OFF(mode),          0.0f,    4.0f},
  {"/pedal/light/gain", P_FLOAT, OFF(lightGain),     1.0f,   20.0f},
  {"/pedal/light/clip", P_FLOAT, OFF(lightClip),    50.0f, 2000.0f},
  {"/pedal/heavy/gain", P_FLOAT, OFF(heavyGain),     1.0f,   40.0f},
  {"/pedal/heavy/clip", P_FLOAT, OFF(heavyClip),    50.0f, 2000.0f},
  {"/pedal/fuzz/drive", P_FLOAT, OFF(fuzzDrive),     1.0f,  200.0f},
  {"/pedal/fuzz/pos",   P_FLOAT, OFF(fuzzPos),      50.0f, 2000.0f},
  {"/pedal/fuzz/neg",   P_FLOAT, OFF(fuzzNeg),      50.0f, 2000.0f},
  {"/pedal/fuzz/level", P_FLOAT, OFF(fuzzLevel),     0.0f,    1.5f},
  {"/pedal/level",      P_FLOAT, OFF(outLevel),      0.0f,    2.0f},
  {"/pedal/gate/on",    P_INT,   OFF(gateEnabled),   0.0f,    1.0f},
  {"/pedal/gate/open",  P_FLOAT, OFF(gateOpen),      0.0f,  500.0f},
  {"/pedal/gate/close", P_FLOAT, OFF(gateClose),     0.0f,  500.0f},
  {"/pedal/cutoff",     P_FLOAT, OFF(cutoffHz),    200.0f, 5500.0f},
  {"/pedal/reverb/on",  P_INT, OFF(reverbEnabled), 0.0f, 1.0f},
  {"/pedal/reverb/wet", P_FLOAT, OFF(reverbWet), 0.0f, 0.6f},
  {"/pedal/reverb/size", P_FLOAT, OFF(reverbSize), 0.5f, 1.5f},
  {"/pedal/reverb/decay", P_FLOAT, OFF(reverbDecay), 0.2f, 0.92f},
};
const size_t NUM_PARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);

void settingsDefaults(Settings &s, float fs) {
  s.mode = 0;
  s.lightGain = 4.0f;  s.lightClip = 900.0f;
  s.heavyGain = 8.0f;  s.heavyClip = 600.0f;
  s.fuzzDrive = 50.0f; s.fuzzPos = 700.0f; s.fuzzNeg = 500.0f; s.fuzzLevel = 0.8f;
  s.outLevel = 1.0f;
  s.gateEnabled = 1;   s.gateOpen = 25.0f; s.gateClose = 15.0f;
  s.cutoffHz = 4000.0f;
  settingsFinalize(s, fs);
  s.reverbEnabled = 0;
  s.reverbWet = 0.35f;
  s.reverbSize = 1.0f;
  s.reverbDecay = 0.75f;
}

bool settingsFinalize(Settings &s, float fs) {
  bool adjusted = false;
  if (s.gateClose > s.gateOpen) {   // hysteresis cant invert
    s.gateClose = s.gateOpen;
    adjusted = true;
  }
  s.lpfAlpha = 1.0f - expf(-2.0f * 3.14159265f * s.cutoffHz / fs);
  return adjusted;
}

const ParamDef *findParam(const char *address) {
  for (size_t i = 0; i < NUM_PARAMS; i++)
    if (strcmp(PARAMS[i].address, address) == 0) return &PARAMS[i];
  return nullptr;
}

SetResult applyParam(Settings &s, const ParamDef *p, float v) {
  if (!__builtin_isfinite(v)) return SET_BAD_VALUE;
  SetResult r = SET_OK;
  if (v < p->minV) { v = p->minV; r = SET_CLAMPED; }
  if (v > p->maxV) { v = p->maxV; r = SET_CLAMPED; }
  char *field = reinterpret_cast<char *>(&s) + p->offset;
  if (p->kind == P_INT) {
    int32_t iv = (int32_t)floorf(v + 0.5f);
    memcpy(field, &iv, sizeof iv);
  } else {
    memcpy(field, &v, sizeof v);
  }
  return r;
}

float readParam(const Settings &s, const ParamDef *p) {
  const char *field = reinterpret_cast<const char *>(&s) + p->offset;
  if (p->kind == P_INT) { int32_t iv; memcpy(&iv, field, sizeof iv); return (float)iv; }
  float fv; memcpy(&fv, field, sizeof fv); return fv;
}
