
#include "pedal_core.h"
#include <WDT.h>  // WATCHDOG: UNO R4 hardware watchdog

// ===== PINS =====
const int guitarInput = A1;
const int audioOutput = A0;
const int buttonPin = 2;

// ===== PEDAL STATE =====
const Pedal::Config config;
Pedal::ControlState control;
Pedal::AudioState audio;

const float alpha = Pedal::computeAlpha(config.cutoffHz);

volatile bool buttonInterrupt = false;
uint32_t nextSampleTime;

// ===== WATCHDOG =====
const uint32_t watchdogTimeoutMs = 2000;
const uint32_t watchdogRefreshPeriodMs = 250;

uint32_t lastWatchdogRefreshMs = 0;
bool audioProgressSinceRefresh = false;

// ===== DIAGNOSTICS =====
#ifndef PEDAL_DIAGNOSTICS
#define PEDAL_DIAGNOSTICS 0
#endif

#if PEDAL_DIAGNOSTICS
uint32_t processedSamples = 0;
uint32_t missedDeadlines = 0;
uint32_t maxProcessingUs = 0;
int minAdc = 4095, maxAdc = 0;
uint32_t lastStatsMs = 0;
#endif

// ===== BUTTON INTERRUPT =====
void buttonISR() {
  buttonInterrupt = true;
}

void setup() {
  analogReadResolution(12);
  analogWriteResolution(12);

  pinMode(buttonPin, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(buttonPin),
    buttonISR,
    FALLING
  );

  analogWrite(audioOutput, Pedal::MIDPOINT);
  nextSampleTime = micros();

#if PEDAL_DIAGNOSTICS
  Serial.begin(115200);
  lastStatsMs = millis();
#endif

  // ===== WATCHDOG INITIALIZATION =====
  // Start a hardware watchdog with a ~2 second timeout.
  if (!WDT.begin(watchdogTimeoutMs)) {
    // Initialization failed: keep output at midpoint.
    analogWrite(audioOutput, Pedal::MIDPOINT);

    // Stop normal operation rather than run unprotected.
    while (true) {
      // Watchdog was not successfully started.
    }
  }

  lastWatchdogRefreshMs = millis();
  audioProgressSinceRefresh = false;
}

void loop() {
  // ===== BUTTON HANDLING =====
  noInterrupts();
  bool pressed = buttonInterrupt;
  buttonInterrupt = false;
  interrupts();

  Pedal::updateControl(control, pressed, millis());

  // ===== AUDIO PROCESSING =====
  if ((int32_t)(micros() - nextSampleTime) >= 0) {

#if PEDAL_DIAGNOSTICS
    uint32_t startUs = micros();

    if ((int32_t)(startUs - nextSampleTime) >=
        (int32_t)Pedal::SAMPLE_PERIOD_US) {
      ++missedDeadlines;
    }
#endif

    nextSampleTime += Pedal::SAMPLE_PERIOD_US;

    int sample = analogRead(guitarInput);

#if PEDAL_DIAGNOSTICS
    if (sample < minAdc) minAdc = sample;
    if (sample > maxAdc) maxAdc = sample;
#endif

    int output = Pedal::processSample(
      sample, control, audio, config, alpha
    );

    analogWrite(audioOutput, output);

    // WATCHDOG: An audio update completed successfully.
    audioProgressSinceRefresh = true;

#if PEDAL_DIAGNOSTICS
    ++processedSamples;

    uint32_t elapsed = micros() - startUs;

    if (elapsed > maxProcessingUs) {
      maxProcessingUs = elapsed;
    }
#endif
  }

  // ===== WATCHDOG REFRESH =====
  uint32_t now = millis();

  if (now - lastWatchdogRefreshMs >=
      watchdogRefreshPeriodMs) {

    // Only refresh if the audio loop made progress.
    if (audioProgressSinceRefresh) {
      WDT.refresh();

      audioProgressSinceRefresh = false;
      lastWatchdogRefreshMs = now;
    }

    // Otherwise, do not refresh.
    // The watchdog will eventually reset the Arduino.
  }

  // ===== DIAGNOSTICS =====
#if PEDAL_DIAGNOSTICS
  if (now - lastStatsMs >= 1000) {

    Serial.print("mode=");
    Serial.print(control.mode);

    Serial.print(" samples=");
    Serial.print(processedSamples);

    Serial.print(" late=");
    Serial.print(missedDeadlines);

    Serial.print(" maxProcessUs=");
    Serial.print(maxProcessingUs);

    Serial.print(" adcMin=");
    Serial.print(minAdc);

    Serial.print(" adcMax=");
    Serial.println(maxAdc);

    processedSamples = 0;
    missedDeadlines = 0;
    maxProcessingUs = 0;

    minAdc = 4095;
    maxAdc = 0;

    lastStatsMs = now;
  }
#endif
}
