// CSCI 1600 pedal unit + software integration tests.
// Upload this sketch to the Uno R4 WiFi, open Serial Monitor at 115200 baud.
// Tests run once in setup(); no guitar/amp required.
// This uses the EXACT SAME pedal_core.h as the production distortion_pedal sketch.
#include "pedal_core.h"
#include <math.h>

using namespace Pedal;
int passed = 0;
int failed = 0;

void check(bool condition, const char *description) {
  Serial.print(condition ? F("PASS: ") : F("FAIL: "));
  Serial.println(description);
  if (condition) ++passed;
  else ++failed;
}
void checkNear(float actual, float expected, float tolerance, const char *description) {
  check(fabsf(actual - expected) <= tolerance, description);
}

void testStateMachine() {
  Serial.println(F("\n=== MAIN CONTROL STATE MACHINE ==="));
  ControlState s;
  check(s.mode == 0 && s.lastPress == 0, "Starts in S0 CLEAN; lastPress = 0");
  // All four valid transitions.
  check(updateControl(s, true, 200) && s.mode == 1 && s.lastPress == 200, "S0 -> S1 valid press");
  check(updateControl(s, true, 400) && s.mode == 2 && s.lastPress == 400, "S1 -> S2 valid press");
  check(updateControl(s, true, 600) && s.mode == 3 && s.lastPress == 600, "S2 -> S3 valid press");
  check(updateControl(s, true, 800) && s.mode == 0 && s.lastPress == 800, "S3 -> S0 valid press");
  // For each state, verify both categories of non-transition.
  for (int mode = 0; mode < 4; ++mode) {
    ControlState n;
    n.mode = (uint8_t)mode;
    n.lastPress = 1000;
    bool unchangedNoPress = !updateControl(n, false, 1300) && n.mode == mode && n.lastPress == 1000;
    bool unchangedBounce = !updateControl(n, true, 1199) && n.mode == mode && n.lastPress == 1000;
    char name[60];
    snprintf(name, sizeof(name), "S%d no press -> S%d (non-transition)", mode, mode);
    check(unchangedNoPress, name);
    snprintf(name, sizeof(name), "S%d early press -> S%d (non-transition)", mode, mode);
    check(unchangedBounce, name);
  }
  ControlState boundary;
  check(!updateControl(boundary, true, 199) && boundary.mode == 0, "First press at 199 ms rejected");
  check(updateControl(boundary, true, 200) && boundary.mode == 1, "Press at exactly 200 ms accepted");
  check(!updateControl(boundary, true, 200) && boundary.mode == 1, "Second press at same time rejected");
  check(!updateControl(boundary, true, 399) && boundary.mode == 1, "Debounce at 199 ms rejected");
  check(updateControl(boundary, true, 400) && boundary.mode == 2, "Debounce at 200 ms accepted");
  ControlState rollover;
  rollover.mode = 3;
  rollover.lastPress = UINT32_MAX - 100u;
  check(updateControl(rollover, true, 100) && rollover.mode == 0,
        "Unsigned millis rollover still permits valid press");
}

void testDistortion() {
  Serial.println(F("\n=== EFFECT ALGORITHMS ==="));
  Config c;
  checkNear(applyEffect(123, 0, c), 123, 0.001f, "Clean preserves positive input");
  checkNear(applyEffect(-123, 0, c), -123, 0.001f, "Clean preserves negative input");
  checkNear(applyEffect(100, 1, c), 400, 0.001f, "Light 4x gain below clipping");
  checkNear(applyEffect(-100, 1, c), -400, 0.001f, "Light negative gain");
  checkNear(applyEffect(225, 1, c), 900, 0.001f, "Light +clip boundary");
  checkNear(applyEffect(-225, 1, c), -900, 0.001f, "Light -clip boundary");
  checkNear(applyEffect(300, 1, c), 900, 0.001f, "Light positive clipping");
  checkNear(applyEffect(-300, 1, c), -900, 0.001f, "Light negative clipping");
  checkNear(applyEffect(50, 2, c), 400, 0.001f, "Heavy 8x gain below clipping");
  checkNear(applyEffect(-50, 2, c), -400, 0.001f, "Heavy negative gain");
  checkNear(applyEffect(75, 2, c), 600, 0.001f, "Heavy +clip boundary");
  checkNear(applyEffect(-75, 2, c), -600, 0.001f, "Heavy -clip boundary");
  checkNear(applyEffect(100, 2, c), 600, 0.001f, "Heavy positive clipping");
  checkNear(applyEffect(-100, 2, c), -600, 0.001f, "Heavy negative clipping");
  checkNear(fuzzEffect(0, c), 0, 0.001f, "Fuzz zero input");
  check(fuzzEffect(100, c) > 0 && fuzzEffect(-100, c) < 0, "Fuzz preserves input sign");
  checkNear(fuzzEffect(1000, c), 490, 0.2f, "Fuzz positive asymptote");
  checkNear(fuzzEffect(-1000, c), -350, 0.2f, "Fuzz negative asymptote");
  check(isfinite(fuzzEffect(2047, c)) && isfinite(fuzzEffect(-2048, c)), "Fuzz finite at ADC endpoints");
}

void testGate() {
  Serial.println(F("\n=== NOISE GATE ==="));
  Config c;
  ControlState ctl;
  AudioState s;
  processSample(2048, ctl, s, c, 1.0f);
  check(!s.gateOpen && s.gateGain == 0, "Silence keeps gate closed");
  processSample(3048, ctl, s, c, 1.0f);
  check(s.gateOpen && s.gateGain > 0 && s.gateGain < 1, "Loud input opens gate gradually");
  s.envelope = 55; s.gateOpen = true; s.gateGain = 0.8f;
  processSample(2048, ctl, s, c, 1.0f);
  check(s.gateOpen, "Gate remains open between thresholds");
  s.envelope = 49; s.gateOpen = true; s.gateGain = 0.8f;
  processSample(2048, ctl, s, c, 1.0f);
  check(!s.gateOpen && s.gateGain < 0.8f && s.gateGain > 0, "Gate closes gradually below close threshold");
  c.noiseGateEnabled = false;
  AudioState bypass;
  bypass.envelope = 12;
  int out = processSample(2148, ctl, bypass, c, 1.0f);
  check(out == 2148 && bypass.envelope == 12 && bypass.gateGain == 0, "Disabled gate bypasses processing");
  c.noiseGateEnabled = true;
  AudioState boundary;
  boundary.envelope = c.gateOpenThreshold;
  processSample(2113, ctl, boundary, c, 1.0f);
  check(!boundary.gateOpen, "Gate does not open at exact opening threshold");
  boundary.gateOpen = true; boundary.envelope = c.gateCloseThreshold;
  processSample(2098, ctl, boundary, c, 1.0f);
  check(boundary.gateOpen, "Gate does not close at exact closing threshold");
}

void testFilterAndOutput() {
  Serial.println(F("\n=== LOW-PASS FILTER AND DAC BOUNDS ==="));
  Config c;
  c.noiseGateEnabled = false;
  ControlState ctl;
  float a = computeAlpha(c.cutoffHz);
  check(a > 0 && a < 1, "Filter coefficient between 0 and 1");
  AudioState step;
  int first = processSample(2248, ctl, step, c, a);
  check(first > 2048 && first < 2248, "Filter smooths a sudden step");
  for (int i = 0; i < 100; ++i) processSample(2248, ctl, step, c, a);
  checkNear(step.filtered, 200.0f, 0.25f, "Filter converges to constant input");
  AudioState decay;
  processSample(3048, ctl, decay, c, a);
  float peak = decay.filtered;
  processSample(2048, ctl, decay, c, a);
  check(decay.filtered > 0 && decay.filtered < peak, "Filter decays after impulse");
  AudioState bounds;
  check(processSample(-50000, ctl, bounds, c, 1.0f) == 0, "DAC saturates negative extreme at 0");
  check(processSample(50000, ctl, bounds, c, 1.0f) == 4095, "DAC saturates positive extreme at 4095");
  // A known sinusoidal input should be attenuated more at high frequency.
  auto gainForHz = [&](float hz) -> float {
    AudioState f;
    float sinSq = 0, outSq = 0;
    for (int i = 0; i < 700; ++i) {
      float x = 120.0f * sinf(2.0f * 3.14159265f * hz * i * 83.0e-6f);
      int adc = (int)(2048 + x);
      int out = processSample(adc, ctl, f, c, a);
      if (i > 100) {
        sinSq += (float)(adc - 2048) * (float)(adc - 2048);
        outSq += (float)(out - 2048) * (float)(out - 2048);
      }
    }
    return sqrtf(outSq / sinSq);
  };
  check(gainForHz(5000) < gainForHz(200), "Filter attenuates high frequency more than low");
}

void testSoftwareIntegration() {
  Serial.println(F("\n=== BUTTON TO EFFECT INTEGRATION ==="));
  Config c;
  c.noiseGateEnabled = false;
  ControlState ctl;
  AudioState s;
  int clean = processSample(2148, ctl, s, c, 1.0f);
  bool accepted = updateControl(ctl, true, 200);
  int light = processSample(2148, ctl, s, c, 1.0f);
  check(clean == 2148 && accepted && ctl.mode == 1 && light == 2448,
        "IT-01 valid button event changes CLEAN to LIGHT processing");
  bool rejected = updateControl(ctl, true, 250);
  int stillLight = processSample(2148, ctl, s, c, 1.0f);
  check(!rejected && ctl.mode == 1 && stillLight == 2448,
        "IT-01 button bounce does not change the effect");
}

void setup() {
  Serial.begin(115200);
  // USB serial may take a moment to enumerate; do not hang indefinitely.
  unsigned long started = millis();
  while (!Serial && millis() - started < 2500) { delay(10); }
  Serial.println(F("\nCSCI 1600 - DISTORTION PEDAL TEST SUITE"));
  Serial.println(F("Runs on Arduino Uno R4 WiFi; no guitar required"));
  testStateMachine();
  testDistortion();
  testGate();
  testFilterAndOutput();
  testSoftwareIntegration();
  Serial.println(F("\n============================"));
  Serial.print(F("TOTAL: ")); Serial.print(passed);
  Serial.print(F(" PASS, ")); Serial.print(failed); Serial.println(F(" FAIL"));
  Serial.println(F("============================"));
}
void loop() { /* Tests run once. Reset the board to repeat. */ }
