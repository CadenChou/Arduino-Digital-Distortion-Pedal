// CSCI 1600 physical integration diagnostics for the distortion pedal.
// Upload instead of the main pedal sketch. Serial Monitor at 115200 baud.
// Keep amplifier volume LOW before selecting the DAC tone or audio passthrough.
#include "pedal_core.h"

const int guitarInput = A1;
const int audioOutput = A0;
const int buttonPin = 2;
volatile bool buttonInterrupt = false;
Pedal::ControlState control;
Pedal::AudioState audio;
Pedal::Config config;
float alpha;
uint32_t nextSample;
uint32_t lastStatus = 0;
uint32_t sampleCount = 0;
int minSample = 4095, maxSample = 0;
char testMode = 'i'; // i idle, a ADC monitor, p processing, t DAC test tone

void buttonISR() { buttonInterrupt = true; }

void printMenu() {
  Serial.println(F("\n=== PEDAL HARDWARE TESTS ==="));
  Serial.println(F("Press physical D2 button: mode should cycle 0->1->2->3->0"));
  Serial.println(F("a: sample guitar/ADC and print min/max once per second"));
  Serial.println(F("p: process live guitar through selected effect to DAC"));
  Serial.println(F("t: output quiet 500 Hz DAC test tone (AMPLIFIER LOW!)"));
  Serial.println(F("i: idle; hold DAC at midpoint (2048)"));
  Serial.println(F("h: show this menu"));
  Serial.println(F("Pass/fail for electrical and audible results must be recorded manually."));
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogWriteResolution(12);
  pinMode(buttonPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(buttonPin), buttonISR, FALLING);
  alpha = Pedal::computeAlpha(config.cutoffHz);
  analogWrite(audioOutput, Pedal::MIDPOINT);
  nextSample = micros();
  printMenu();
}

void loop() {
  noInterrupts();
  bool pressed = buttonInterrupt;
  buttonInterrupt = false;
  interrupts();
  if (Pedal::updateControl(control, pressed, millis())) {
    Serial.print(F("BUTTON: accepted mode = "));
    Serial.println(control.mode);
  }

  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'h') { printMenu(); continue; }
    if (c == 'a' || c == 'p' || c == 't' || c == 'i') {
      testMode = c;
      audio = Pedal::AudioState();
      minSample = 4095; maxSample = 0; sampleCount = 0;
      nextSample = micros();
      analogWrite(audioOutput, Pedal::MIDPOINT);
      Serial.print(F("DIAGNOSTIC MODE: ")); Serial.println(testMode);
    }
  }

  if ((int32_t)(micros() - nextSample) >= 0) {
    nextSample += Pedal::SAMPLE_PERIOD_US;
    if (testMode == 'a' || testMode == 'p') {
      int value = analogRead(guitarInput);
      if (value < minSample) minSample = value;
      if (value > maxSample) maxSample = value;
      ++sampleCount;
      if (testMode == 'p') {
        int dac = Pedal::processSample(value, control, audio, config, alpha);
        analogWrite(audioOutput, dac);
      }
    } else if (testMode == 't') {
      // Approximate 500 Hz square wave, centered near 2048; modest amplitude.
      int dac = ((micros() / 1000u) & 1u) ? 2198 : 1898;
      analogWrite(audioOutput, dac);
    }
  }

  if ((uint32_t)(millis() - lastStatus) >= 1000u) {
    lastStatus = millis();
    if (testMode == 'a' || testMode == 'p') {
      Serial.print(F("ADC min=")); Serial.print(minSample);
      Serial.print(F(" max=")); Serial.print(maxSample);
      Serial.print(F(" samples=")); Serial.print(sampleCount);
      Serial.print(F(" mode=")); Serial.println(control.mode);
      minSample = 4095; maxSample = 0; sampleCount = 0;
    }
  }
}
