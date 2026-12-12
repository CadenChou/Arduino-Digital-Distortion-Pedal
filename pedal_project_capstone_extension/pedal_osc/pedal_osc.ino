// pedal_osc.ino
// arduino uno r4 wifi. guitar in on A1, out on A0, mode button on pin 2.
// the pedal makes its own wifi network PedalNet (pw pedal1234) at 192.168.4.1.
// send osc to port 8000, replies go to the last sender on port 9000.
// serial (115200, newline): m, dump, save N, load N, /pedal/<param> <value>

#include <Arduino.h>
#include "FspTimer.h"
#include <WiFiS3.h>
#include <WiFiUdp.h>
#include "params.h"
#include "dsp.h"
#include "osc.h"
#include "control.h"
#include "timing_stats.h"
#include "net_types.h"
#include "presets.h"
#include <EEPROM.h>
#include <WDT.h>


// watchdog
volatile uint32_t audioHeartbeat = 0;
uint32_t lastAudioHeartbeat = 0;
bool watchdogEnabled = false;

// config
#define INPUT_SOURCE_SINE 0          // 1 = internal 220 Hz test tone, 0 = read A1
const char     AP_SSID[] = "PedalNet";
const char     AP_PASS[] = "pedal1234";  // WPA2 needs >= 8 characters
const uint16_t OSC_RX_PORT = 8000;
const uint16_t OSC_TX_PORT = 9000;
const uint32_t METER_INTERVAL_MS = 66;    // ~15 meter updates per second
const int      MAX_PACKETS_PER_PASS = 16; // hard cap per loop pass
const uint32_t DRAIN_BUDGET_US = 20000;   // stop draining after ~20 ms, then publish
const float    SAMPLE_RATE = 12000.0f;
const float    SMOOTH_MS = 8.0f;          // parameter ramp time constant
const uint8_t  AUDIO_IRQ_PRIORITY = 2;    // fixes late samples

void printAllParams();
void nextMode();

// pins
const int guitarInput = A1;
const int audioOutput = A0;
const int buttonPin   = 2;
const int MIDPOINT    = 2048;

// test tone
const float testToneHz  = 220.0f;
const float testToneAmp = 300.0f;
const int   TABLE_SIZE  = 256;
float sineTable[TABLE_SIZE];
float phase = 0.0f, phaseInc;

// settings / dsp
SettingsStore store;     // read by ISR, published by loop()
Settings working;        // loop()'s private copy that gets edited
DspState dsp;            // touched only by the ISR after setup()
float smoothK;
FspTimer audioTimer;

// written by the isr, read by loop()
volatile uint32_t isrSeenGen = 0;   // settings generation the ISR last used
volatile float   meterEnv  = 0.0f;
volatile uint8_t meterGate = 0;

// presets
class EepromStorage : public PresetStorage {
 public:
  uint8_t read(int addr) override { return EEPROM.read(addr); }
  void write(int addr, uint8_t v) override { EEPROM.update(addr, v); }  // skips unchanged bytes
  int size() const override { return (int)EEPROM.length(); }
};
EepromStorage eepromStore;
int currentPreset = -1;

// button
volatile bool buttonInterrupt = false;
unsigned long lastPress = 0;
void buttonISR() { buttonInterrupt = true; }

// network
WiFiUDP udp;
bool wifiUp = false;
bool haveClient = false;
IPAddress clientIp;

// counters, reset every stats print
uint32_t rxPackets = 0, rxRejected = 0, txPackets = 0;
uint32_t publishes = 0;          // settings publishes 
uint32_t batchMax = 0;           // most packets drained in one loop pass
uint32_t ctlMaxUs = 0;           // first packet read -> settings published
uint32_t rxTotal = 0;            // never reset, for /pedal/stats
uint32_t curPacketUs = 0;        // when the packet being handled was read

CallTimer rxCall;     // udp.parsePacket()
CallTimer rdCall;     // udp.read()
CallTimer txCall;     // udp.beginPacket + write + endPacket
CallTimer loopTime;   // one full loop() pass

// audio timing stats
volatile TimingStats stats;
uint32_t lastStartCycles = 0;
uint32_t cyclesPerSample;

void resetStats(volatile TimingStats &s) {
  s.samples = 0;
  s.periodMin = 0xFFFFFFFF; s.periodMax = 0; s.periodSum = 0;
  s.durMin    = 0xFFFFFFFF; s.durMax    = 0; s.durSum    = 0;
  s.lateCount = 0;
}

void enableCycleCounter() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

// audio isr, runs every 83 us so nothing blocking in here
void processSample() {
  uint32_t t0 = DWT->CYCCNT;
  if (lastStartCycles != 0) {
    uint32_t period = t0 - lastStartCycles;
    if (period < stats.periodMin) stats.periodMin = period;
    if (period > stats.periodMax) stats.periodMax = period;
    stats.periodSum += period;
    if (period > cyclesPerSample + cyclesPerSample / 2) stats.lateCount++;
  }
  lastStartCycles = t0;

  float x;
#if INPUT_SOURCE_SINE
  phase += phaseInc;
  if (phase >= 1.0f) phase -= 1.0f;
  x = testToneAmp * sineTable[(int)(phase * TABLE_SIZE) & (TABLE_SIZE - 1)];
#else
  x = (float)analogRead(guitarInput) - MIDPOINT;
#endif

  const Settings &s = store.active();
  isrSeenGen = store.generation();   // for the ping reply
  float y = dspProcess(dsp, s, x, smoothK);

  int out = (int)(MIDPOINT + y);
  if (out < 0) out = 0; else if (out > 4095) out = 4095;
  analogWrite(audioOutput, out);

  meterEnv  = dsp.envelope;
  meterGate = dsp.gateIsOpen ? 1 : 0;

  uint32_t dur = DWT->CYCCNT - t0;
  if (dur < stats.durMin) stats.durMin = dur;
  if (dur > stats.durMax) stats.durMax = dur;
  stats.durSum += dur;
  stats.samples++;
  audioHeartbeat++;
}

void audioTimerCallback(timer_callback_args_t __attribute__((unused)) *args) {
  processSample();
}

bool startAudioTimer() {
  uint8_t timerType = GPT_TIMER;
  int8_t ch = FspTimer::get_available_timer(timerType);
  if (ch < 0) ch = FspTimer::get_available_timer(timerType, true);
  if (ch < 0) return false;
  if (!audioTimer.begin(TIMER_MODE_PERIODIC, timerType, ch,
                        SAMPLE_RATE, 0.0f, audioTimerCallback)) return false;
  if (!audioTimer.setup_overflow_irq(AUDIO_IRQ_PRIORITY)) return false;
  if (!audioTimer.open()) return false;
  return audioTimer.start();
}

// osc out
void sendPacket(const uint8_t *buf, size_t n) {
  if (!wifiUp || !haveClient || n == 0) return;
  uint32_t t0 = micros();
  udp.beginPacket(clientIp, OSC_TX_PORT);
  udp.write(buf, n);
  udp.endPacket();
  txCall.add(micros() - t0);
  txPackets++;
}

void sendOsc(const char *addr, char type, float f, int32_t i) {
  uint8_t buf[64];
  sendPacket(buf, oscWrite(buf, sizeof buf, addr, type, f, i));
}

void sendMeter() {
  OscArg a[2];
  a[0].f = meterEnv;
  a[1].i = meterGate;
  uint8_t buf[64];
  sendPacket(buf, oscWriteArgs(buf, sizeof buf, "/pedal/meter", "fi", a));
}

void sendParam(const ParamDef *p) {
  float v = readParam(working, p);
  if (p->kind == P_INT) sendOsc(p->address, 'i', 0.0f, (int32_t)v);
  else                  sendOsc(p->address, 'f', v, 0);
}

void sendAllParams() {
  for (size_t i = 0; i < NUM_PARAMS; i++) sendParam(&PARAMS[i]);
}

void printAllParams() {
  for (size_t i = 0; i < NUM_PARAMS; i++) {
    Serial.print(PARAMS[i].address); Serial.print(F(" = "));
    Serial.println(readParam(working, &PARAMS[i]), 3);
  }
}

// control. messages change working in order, sending waits for finishBatch()
int paramIndex(const ParamDef *p) { return (int)(p - PARAMS); }

void applyMessage(const OscMessage &m, bool fromNetwork, Batch &b) {
  ControlResult r = handleMessage(working, m, SAMPLE_RATE);
  switch (r.kind) {
    case CTRL_SET:
    case CTRL_SET_CLAMPED:
      b.dirty = true;
      if (r.kind == CTRL_SET_CLAMPED) b.echoMask |= 1u << paramIndex(r.param);
      if (r.otherFieldAdjusted)
        b.echoMask |= 1u << paramIndex(findParam("/pedal/gate/close"));
      if (!fromNetwork) {
        Serial.print(r.param->address); Serial.print(F(" = "));
        Serial.print(readParam(working, r.param), 3);
        if (r.kind == CTRL_SET_CLAMPED) Serial.print(F("  (clamped)"));
        Serial.println();
      }
      break;
    case CTRL_HELLO:
      Serial.print(F("client connected from ")); Serial.println(clientIp);
      b.dump = true;
      break;
    case CTRL_DUMP:
      b.dump = true;
      if (!fromNetwork) printAllParams();
      break;
    case CTRL_STATS:
      b.stats = true;
      break;
    case CTRL_PING:
      b.ping = true;
      b.pingSeq = r.slot;
      b.pingRecvUs = curPacketUs;
      b.dirty = true;      // publish so the ping takes the normal path
      break;
    case CTRL_PRESET_SAVE: {
      uint32_t t0 = micros();
      PresetResult pr = presetSave(eepromStore, r.slot, working);
      if (pr == PRESET_OK) presetSetBootSlot(eepromStore, r.slot);
      uint32_t dt = micros() - t0;
      Serial.print(F("preset save ")); Serial.print(r.slot);
      Serial.print(F(": ")); Serial.print(presetResultName(pr));
      Serial.print(F(" (")); Serial.print(dt); Serial.println(F(" us incl. boot record)"));
      if (pr == PRESET_OK) { b.presetSaved = r.slot; currentPreset = r.slot; }
      else b.presetError = r.slot;
      break;
    }
    case CTRL_PRESET_LOAD: {
      uint32_t t0 = micros();
      PresetResult pr = presetLoad(eepromStore, r.slot, working, SAMPLE_RATE);
      if (pr == PRESET_OK) presetSetBootSlot(eepromStore, r.slot);
      uint32_t dt = micros() - t0;
      Serial.print(F("preset load ")); Serial.print(r.slot);
      Serial.print(F(": ")); Serial.print(presetResultName(pr));
      Serial.print(F(" (")); Serial.print(dt); Serial.println(F(" us)"));
      if (pr == PRESET_OK) {
        b.presetLoaded = r.slot; currentPreset = r.slot;
        b.dirty = true;
        b.dump = true;
      } else {
        b.presetError = r.slot;
      }
      break;
    }
    default:
      rxRejected++;
      Serial.print(F("rejected: ")); Serial.print(m.address ? m.address : "(null)");
      Serial.print(F(" -> ")); Serial.println(controlKindName(r.kind));
      break;
  }
}

void finishBatch(Batch &b) {
  if (b.dirty) {
    store.publish(working);
    publishes++;
    uint32_t dt = micros() - b.startUs;
    if (dt > ctlMaxUs) ctlMaxUs = dt;
  }
  if (b.ping) {
    // wait (max 2 ms) for the isr to pick up the new settings
    const uint32_t gen = store.generation();
    const uint32_t w0 = micros();
    while (isrSeenGen != gen && micros() - w0 < 2000) {}
    const uint32_t pickupUs = micros();
    OscArg a[2];
    a[0].i = b.pingSeq;
    a[1].i = (int32_t)(pickupUs - b.pingRecvUs);
    uint8_t buf[48];
    uint32_t t0 = micros();
    sendPacket(buf, oscWriteArgs(buf, sizeof buf, "/pedal/pong", "ii", a));
    a[1].i = (int32_t)(micros() - t0);
    sendPacket(buf, oscWriteArgs(buf, sizeof buf, "/pedal/pongtx", "ii", a));
  }
  if (b.dump) {
    sendAllParams();                       

    if (currentPreset >= 0 && b.presetLoaded < 0)
      sendOsc("/pedal/preset/loaded", 'i', 0.0f, currentPreset);
  } else {
    for (size_t i = 0; i < NUM_PARAMS; i++)
      if (b.echoMask & (1u << i)) sendParam(&PARAMS[i]);
  }
  if (b.stats) sendOsc("/pedal/rxtotal", 'i', 0.0f, (int32_t)rxTotal);
  if (b.presetSaved >= 0)  sendOsc("/pedal/preset/saved",  'i', 0.0f, b.presetSaved);
  if (b.presetLoaded >= 0) sendOsc("/pedal/preset/loaded", 'i', 0.0f, b.presetLoaded);
  if (b.presetError >= 0)  sendOsc("/pedal/preset/error",  'i', 0.0f, b.presetError);
}

// network in
void pollNetwork() {
  if (!wifiUp) return;
  Batch b = {false, false, false, 0, 0, -1, -1, -1, false, 0, 0};
  int drained = 0;

  const uint32_t passStart = micros();

  while (drained < MAX_PACKETS_PER_PASS &&
         (drained == 0 || micros() - passStart < DRAIN_BUDGET_US)) {
    uint32_t t0 = micros();
    int n = udp.parsePacket();
    curPacketUs = micros();
    rxCall.add(curPacketUs - t0);
    if (n <= 0) break;
    if (drained == 0) b.startUs = micros();
    drained++;
    rxPackets++;
    rxTotal++;

    static uint8_t buf[256];
    size_t want = (n < (int)sizeof buf) ? (size_t)n : sizeof buf;
    uint32_t r0 = micros();
    int got = udp.read(buf, want);

    rdCall.add(micros() - r0);
    clientIp = udp.remoteIP();   // reply to the last sender
    haveClient = true;

    if (n > (int)sizeof buf || got <= 0) {
      rxRejected++;
      Serial.println(F("rejected: packet too large"));
      continue;
    }
    OscMessage m;
    OscError e = oscParse(buf, (size_t)got, m);
    if (e != OSC_OK) {

      rxRejected++;
      Serial.print(F("rejected: malformed OSC -> ")); Serial.println(oscErrorName(e));
      continue;
    }
    applyMessage(m, true, b);
  }
  if ((uint32_t)drained > batchMax) batchMax = drained;
  if (drained > 0) finishBatch(b);
}

// serial commands
void pollSerial() {
  static char line[96];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < sizeof line - 1) line[len++] = c;
      continue;
    }
    line[len] = '\0';
    len = 0;
    if (line[0] == '\0') continue;

    if (strcmp(line, "m") == 0) { nextMode(); continue; }
    if (strcmp(line, "dump") == 0) { printAllParams(); continue; }



    char expanded[64];
    if (strncmp(line, "save ", 5) == 0 || strncmp(line, "load ", 5) == 0) {
      snprintf(expanded, sizeof expanded, "/pedal/preset/%.4s %s", line, line + 5);
      strncpy(line, expanded, sizeof line - 1);
      line[sizeof line - 1] = '\0';
    }

    OscMessage m;
    if (parseTextCommand(line, m)) {
      curPacketUs = micros();
      Batch b = {false, false, false, 0, (uint32_t)micros(), -1, -1, -1, false, 0, 0};
      applyMessage(m, false, b);
      finishBatch(b);
    } else {
      Serial.println(F("? use: /pedal/<param> <value>, save N, load N, dump, or m"));
    }
  }
}

// button / mode
void nextMode() {
  working.mode = nextModeValue(working.mode);
  store.publish(working);
  sendOsc("/pedal/mode", 'i', 0.0f, working.mode);   // keep Max in sync

  Serial.print(F("-> mode ")); Serial.println(working.mode);
}

// stats, about once a second
void printStats(uint32_t elapsedMs) {
  TimingStats s;
  noInterrupts();
  s.samples = stats.samples;
  s.periodMin = stats.periodMin; s.periodMax = stats.periodMax; s.periodSum = stats.periodSum;
  s.durMin = stats.durMin; s.durMax = stats.durMax; s.durSum = stats.durSum;
  s.lateCount = stats.lateCount;

  resetStats(stats);
  interrupts();

  if (s.samples < 2) { Serial.println(F("[stats] no samples this window!")); return; }
  const float cPerUs = SystemCoreClock / 1e6f;
  const float secs = elapsedMs / 1000.0f;   // window can run long if loop() is slow

  float pAvg = (float)s.periodSum / (s.samples - 1) / cPerUs;
  float dAvg = (float)s.durSum / s.samples / cPerUs;

  Serial.print(F("mode=")); Serial.print(working.mode);
  Serial.print(F(" | rate=")); Serial.print(s.samples / secs, 0);
  Serial.print(F(" | period us=")); Serial.print(s.periodMin / cPerUs, 1);
  Serial.print('/'); Serial.print(pAvg, 1);
  Serial.print('/'); Serial.print(s.periodMax / cPerUs, 1);
  Serial.print(F(" | work us=")); Serial.print(dAvg, 1);
  Serial.print('/'); Serial.print(s.durMax / cPerUs, 1);
  Serial.print(F(" | late=")); Serial.print(s.lateCount);
  Serial.print(F(" || rx/s=")); Serial.print(rxPackets / secs, 0);
  Serial.print(F(" rej=")); Serial.print(rxRejected);
  Serial.print(F(" pub=")); Serial.print(publishes);
  Serial.print(F(" batchMax=")); Serial.print(batchMax);
  Serial.print(F(" tx/s=")); Serial.print(txPackets / secs, 0);
  Serial.print(F(" ctlMax us=")); Serial.print(ctlMaxUs);
  Serial.print(F(" || rxCall us=")); Serial.print(rxCall.avg(), 0);
  Serial.print('/'); Serial.print(rxCall.maxUs);
  Serial.print(F(" read us=")); Serial.print(rdCall.avg(), 0);
  Serial.print('/'); Serial.print(rdCall.maxUs);
  Serial.print(F(" txCall us=")); Serial.print(txCall.avg(), 0);
  Serial.print('/'); Serial.print(txCall.maxUs);
  Serial.print(F(" loop us=")); Serial.print(loopTime.avg(), 0);
  Serial.print('/'); Serial.println(loopTime.maxUs);

  rxPackets = rxRejected = txPackets = publishes = batchMax = ctlMaxUs = 0;
  rxCall.reset(); rdCall.reset(); txCall.reset(); loopTime.reset();
}

// setup / loop
void setup() {
  Serial.begin(115200);
  unsigned long t = millis();
  while (!Serial && millis() - t < 3000) {}

  analogReadResolution(12);
  analogWriteResolution(12);
  analogWrite(audioOutput, MIDPOINT);

  pinMode(buttonPin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(buttonPin), buttonISR, FALLING);

  for (int i = 0; i < TABLE_SIZE; i++) sineTable[i] = sinf(2.0f * PI * i / TABLE_SIZE);
  phaseInc = testToneHz / SAMPLE_RATE;

  settingsDefaults(working, SAMPLE_RATE);

  // Boot into the last saved/loaded preset, only if there is a valid one
  int boot = presetGetBootSlot(eepromStore);
  PresetResult bootResult = (boot >= 0) ? presetLoad(eepromStore, boot, working, SAMPLE_RATE)
                                        : PRESET_EMPTY;
  if (bootResult == PRESET_OK) currentPreset = boot;

  store.init(working);
  dspReset(dsp, working);

  smoothK = smoothingCoeff(SMOOTH_MS, SAMPLE_RATE);

  enableCycleCounter();
  cyclesPerSample = (uint32_t)(SystemCoreClock / SAMPLE_RATE);
  resetStats(stats);

  Serial.println(F("\nPedal OSC"));
  Serial.print(F("EEPROM size: ")); Serial.print(EEPROM.length()); Serial.println(F(" bytes"));
  if (currentPreset >= 0) { Serial.print(F("Booted into preset ")); Serial.println(currentPreset); }
  else if (boot >= 0) { Serial.print(F("Boot preset ")); Serial.print(boot);
                        Serial.print(F(" unusable (")); Serial.print(presetResultName(bootResult));
                        Serial.println(F("), using defaults")); }
  else Serial.println(F("No boot preset, using defaults"));
  Serial.println(startAudioTimer() ? F("Audio: timer ISR @ 12 kHz") : F("Audio: TIMER FAILED"));

  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println(F("WiFi module not found; Serial control only."));
  } else {
    Serial.print(F("Starting access point ")); Serial.print(AP_SSID); Serial.println(F("..."));
    int st = WiFi.beginAP(AP_SSID, AP_PASS);
    if (st != WL_AP_LISTENING) {
      Serial.print(F("AP failed, status ")); Serial.println(st);
    } else {
      delay(2000);   // let the AP come up
      udp.begin(OSC_RX_PORT);
      wifiUp = true;
      Serial.print(F("Join WiFi '")); Serial.print(AP_SSID);
      Serial.print(F("' (password ")); Serial.print(AP_PASS);
      Serial.print(F("), send OSC to ")); Serial.print(WiFi.localIP());
      Serial.print(':'); Serial.println(OSC_RX_PORT);
    }
  }
  Serial.println(F("Serial: m | dump | save N | load N | /pedal/<param> <value>"));
  watchdogEnabled = WDT.begin(4000);
}

void loop() {
  uint32_t loopStart = micros();

  noInterrupts();
  bool pressed = buttonInterrupt;
  buttonInterrupt = false;
  interrupts();
  
  if (pressed && millis() - lastPress >= 200) { lastPress = millis(); nextMode(); }

  pollNetwork();
  pollSerial();

  static unsigned long lastMeter = 0;
  if (haveClient && millis() - lastMeter >= METER_INTERVAL_MS) {
    lastMeter = millis();
    sendMeter();
  }

  loopTime.add(micros() - loopStart);

  static unsigned long lastPrint = 0;
  unsigned long now = millis();
  if (now - lastPrint >= 1000) {
    printStats(lastPrint ? now - lastPrint : 1000);
    lastPrint = now;
  }

  uint32_t currentHeartbeat = audioHeartbeat;

  if (watchdogEnabled &&
      currentHeartbeat != lastAudioHeartbeat) {

      lastAudioHeartbeat = currentHeartbeat;
      WDT.refresh();
  }
}
