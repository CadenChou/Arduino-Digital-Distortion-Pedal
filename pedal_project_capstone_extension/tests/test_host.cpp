#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <vector>
#include "../pedal_osc/osc.h"
#include "../pedal_osc/params.h"
#include "../pedal_osc/control.h"
#include "../pedal_osc/dsp.h"
#include "../pedal_osc/presets.h"

static int g_pass = 0, g_fail = 0;
#define CHECK(cond) do { if (cond) g_pass++; else { g_fail++; \
  std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define SECTION(name) std::printf("[%s]\n", name)

const float FS = 12000.0f;

// osc packet builder helpers
struct Pkt {
  std::vector<uint8_t> b;
  void str(const char *s) { size_t n = std::strlen(s); b.insert(b.end(), s, s + n);
                            do b.push_back(0); while (b.size() % 4); }
  void i32(int32_t v) { uint32_t u = (uint32_t)v;
                        for (int k = 3; k >= 0; k--) b.push_back((u >> (8 * k)) & 0xFF); }
  void f32(float f) { uint32_t u; std::memcpy(&u, &f, 4); i32((int32_t)u); }
};

static void testOscParse() {
  SECTION("OSC parser: valid packets");
  {
    Pkt p; p.str("/pedal/mode"); p.str(",i"); p.i32(2);
    OscMessage m;
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_OK);
    CHECK(std::strcmp(m.address, "/pedal/mode") == 0);
    CHECK(m.argc == 1 && m.args[0].type == 'i' && m.args[0].i == 2 && m.args[0].f == 2.0f);
  }
  {
    Pkt p; p.str("/pedal/fuzz/drive"); p.str(",f"); p.f32(37.5f);
    OscMessage m;
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_OK);
    CHECK(m.argc == 1 && m.args[0].f == 37.5f);
  }
  {
    Pkt p; p.str("/pedal/get"); p.str(",");          // zero args, like Max style
    OscMessage m;
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_OK && m.argc == 0);
  }
  {
    Pkt p; p.str("/pedal/get");                       // no type tags at all
    OscMessage m;
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_OK && m.argc == 0);
  }
  {
    Pkt p; p.str("/x"); p.str(",TF");
    OscMessage m;
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_OK);
    CHECK(m.argc == 2 && m.args[0].f == 1.0f && m.args[1].f == 0.0f);
  }

  SECTION("OSC parser: writer round-trip");
  {
    uint8_t buf[64];
    size_t n = oscWrite(buf, sizeof buf, "/pedal/env", 'f', 123.25f, 0);
    CHECK(n == 20);
    OscMessage m;
    CHECK(oscParse(buf, n, m) == OSC_OK && m.argc == 1 && m.args[0].f == 123.25f);
    n = oscWrite(buf, sizeof buf, "/pedal/gate", 'i', 0, -7);
    CHECK(oscParse(buf, n, m) == OSC_OK && m.args[0].i == -7);
    n = oscWrite(buf, sizeof buf, "/pedal/hello", 0, 0, 0);
    CHECK(oscParse(buf, n, m) == OSC_OK && m.argc == 0);
    CHECK(oscWrite(buf, 8, "/pedal/env", 'f', 1, 0) == 0);   // doesn't fit

    OscArg two[2]; two[0].f = 290.5f; two[1].i = 1;           // meter message
    n = oscWriteArgs(buf, sizeof buf, "/pedal/meter", "fi", two);
    CHECK(n == 28);
    CHECK(oscParse(buf, n, m) == OSC_OK && m.argc == 2 &&
          m.args[0].f == 290.5f && m.args[1].i == 1);
    CHECK(oscWriteArgs(buf, sizeof buf, "/x", "s", two) == 0);
    OscArg five[5] = {};
    CHECK(oscWriteArgs(buf, sizeof buf, "/x", "iiiii", five) == 0);
  }

  SECTION("OSC parser: malformed packets are rejected");
  OscMessage m;
  {
    uint8_t b[3] = {'/', 'a', 0};
    CHECK(oscParse(b, 3, m) == OSC_TOO_SHORT);
  }
  {
    Pkt p; p.str("/pedal/mode"); p.str(",i"); p.i32(2); p.b.push_back(0);
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_MISALIGNED);
  }
  {
    Pkt p; p.str("#bundle"); p.i32(0); p.i32(1);
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_BUNDLE_UNSUPPORTED);
  }
  {
    Pkt p; p.str("pedal/mode"); p.str(",i"); p.i32(2);
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_BAD_ADDRESS);
  }
  {
    uint8_t b[8] = {'/', 'a', 'b', 'c', 'd', 'e', 'f', 'g'};   // no NUL
    CHECK(oscParse(b, 8, m) == OSC_BAD_ADDRESS);
  }
  {
    Pkt p; p.str("/pedal/mode"); p.str("i"); p.i32(2);         // missing ','
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_BAD_TYPETAG);
  }
  {
    Pkt p; p.str("/pedal/mode"); p.str(",i");                  // arg missing
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_TRUNCATED);
  }
  {
    Pkt p; p.str("/pedal/mode"); p.str(",s"); p.str("hi");
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_UNSUPPORTED_TYPE);
  }
  {
    Pkt p; p.str("/pedal/mode"); p.str(",i"); p.i32(2); p.i32(99);
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_TRAILING_BYTES);
    CHECK(m.argc == 0);   // make sure rejected packets dont report anything
  }
  {
    Pkt p; p.str("/x"); p.str(",iiiii"); for (int k = 0; k < 5; k++) p.i32(k);
    CHECK(oscParse(p.b.data(), p.b.size(), m) == OSC_TOO_MANY_ARGS);
  }

  SECTION("OSC parser: 200k random packets (no crash, no overread)");
  {
    uint32_t seed = 12345;
    auto rnd = [&]() { seed = seed * 1664525u + 1013904223u; return seed >> 8; };
    int ok = 0;
    for (int iter = 0; iter < 200000; iter++) {
      size_t len = (rnd() % 16) * 4;   // aligned, so deep paths get exercised
      std::vector<uint8_t> b(len);
      for (auto &x : b) {
        uint32_t r = rnd() % 10;       // bias toward OSC vibe bytes
        x = r < 3 ? 0 : r < 4 ? '/' : r < 5 ? ',' : r < 6 ? 'f' : r < 7 ? 'i' : (uint8_t)rnd();
      }
      if (!b.empty() && rnd() % 2) b[0] = '/';
      if (oscParse(b.data(), b.size(), m) == OSC_OK) ok++;
    }
    std::printf("  %d of 200000 random packets happened to be valid\n", ok);
    CHECK(true);
  }
}

static void testParams() {
  SECTION("Parameters: validation");
  Settings s; settingsDefaults(s, FS);
  const ParamDef *drive = findParam("/pedal/fuzz/drive");
  const ParamDef *mode = findParam("/pedal/mode");
  CHECK(drive && mode);
  CHECK(findParam("/pedal/nope") == nullptr);

  CHECK(applyParam(s, drive, 30.0f) == SET_OK && s.fuzzDrive == 30.0f);
  CHECK(applyParam(s, drive, 1e6f) == SET_CLAMPED && s.fuzzDrive == 200.0f);
  CHECK(applyParam(s, drive, -5.0f) == SET_CLAMPED && s.fuzzDrive == 1.0f);
  CHECK(applyParam(s, drive, NAN) == SET_BAD_VALUE && s.fuzzDrive == 1.0f);   // unchanged
  CHECK(applyParam(s, drive, INFINITY) == SET_BAD_VALUE);
  CHECK(applyParam(s, mode, 2.6f) == SET_OK && s.mode == 3);                  // rounds
  CHECK(applyParam(s, mode, 9.0f) == SET_CLAMPED && s.mode == 4);
  CHECK(applyParam(s, mode, -1.0f) == SET_CLAMPED && s.mode == 0);

  SECTION("Control: five button modes wrap exactly once");
  {
    int current = 0;
    for (int expected = 1; expected <= MODE_COUNT; ++expected) {
      current = nextModeValue(current);
      CHECK(current == expected % MODE_COUNT);
    }
  }

  SECTION("Parameters: gate hysteresis can't invert");
  settingsDefaults(s, FS);
  CHECK(!settingsFinalize(s, FS));
  s.gateOpen = 10.0f;                 // below current close (15)
  CHECK(settingsFinalize(s, FS) && s.gateClose == 10.0f);

  SECTION("Parameters: every entry round-trips through readParam");
  settingsDefaults(s, FS);
  for (size_t i = 0; i < NUM_PARAMS; i++) {
    float mid = 0.5f * (PARAMS[i].minV + PARAMS[i].maxV);
    if (PARAMS[i].kind == P_INT) mid = std::floor(mid + 0.5f);
    applyParam(s, &PARAMS[i], mid);
    CHECK(readParam(s, &PARAMS[i]) == mid);
  }
}

static void testControl() {
  SECTION("Control dispatcher");
  Settings s; settingsDefaults(s, FS);
  OscMessage m;
  Pkt p; p.str("/pedal/cutoff"); p.str(",f"); p.f32(2000.0f);
  oscParse(p.b.data(), p.b.size(), m);
  float oldAlpha = s.lpfAlpha;
  ControlResult r = handleMessage(s, m, FS);
  CHECK(r.kind == CTRL_SET && s.cutoffHz == 2000.0f && s.lpfAlpha < oldAlpha);

  // Max sometimes sends ints for float params: must still work
  Pkt p2; p2.str("/pedal/fuzz/drive"); p2.str(",i"); p2.i32(42);
  oscParse(p2.b.data(), p2.b.size(), m);
  CHECK(handleMessage(s, m, FS).kind == CTRL_SET && s.fuzzDrive == 42.0f);

  Pkt p3; p3.str("/pedal/fuzz/drive"); p3.str(",");
  oscParse(p3.b.data(), p3.b.size(), m);
  CHECK(handleMessage(s, m, FS).kind == CTRL_BAD_ARGS);

  Pkt p4; p4.str("/pedal/hello"); p4.str(",");
  oscParse(p4.b.data(), p4.b.size(), m);
  CHECK(handleMessage(s, m, FS).kind == CTRL_HELLO);

  Pkt p4b; p4b.str("/pedal/stats"); p4b.str(",");
  oscParse(p4b.b.data(), p4b.b.size(), m);
  CHECK(handleMessage(s, m, FS).kind == CTRL_STATS);

  SECTION("Coalescing: a burst of sets leaves the newest value");
  {
    Settings w; settingsDefaults(w, FS);
    float last = 0;
    for (int k = 0; k < 500; k++) {
      last = 25.0f + 24.0f * std::sin(k * 0.05f);
      Pkt q; q.str("/pedal/fuzz/drive"); q.str(",f"); q.f32(last);
      OscMessage mm; oscParse(q.b.data(), q.b.size(), mm);
      handleMessage(w, mm, FS);
    }
    SettingsStore st; st.init(s);
    st.publish(w);                              // one publish for the batch
    CHECK(st.active().fuzzDrive == last && st.generation() == 1);
  }

  Pkt p5; p5.str("/pedal/volume"); p5.str(",f"); p5.f32(1);
  oscParse(p5.b.data(), p5.b.size(), m);
  CHECK(handleMessage(s, m, FS).kind == CTRL_UNKNOWN_ADDRESS);

  Pkt p6; p6.str("/pedal/gate/open"); p6.str(",f"); p6.f32(5.0f);
  oscParse(p6.b.data(), p6.b.size(), m);
  r = handleMessage(s, m, FS);
  CHECK(r.kind == CTRL_SET && r.otherFieldAdjusted && s.gateClose == 5.0f);

  SECTION("Serial text commands");
  char a[] = "/pedal/level 0.5";
  CHECK(parseTextCommand(a, m) && m.argc == 1 && m.args[0].f == 0.5f);
  char b[] = "/pedal/get";
  CHECK(parseTextCommand(b, m) && m.argc == 0);
  char c[] = "/pedal/level abc";
  CHECK(!parseTextCommand(c, m));
  char d[] = "/pedal/level 12x";
  CHECK(!parseTextCommand(d, m));
  char e[] = "pedal/level 1";
  CHECK(!parseTextCommand(e, m));
  char f[] = "/pedal/level nan";
  CHECK(parseTextCommand(f, m) && handleMessage(s, m, FS).kind == CTRL_BAD_VALUE);
}

static void testStore() {
  SECTION("Double buffer");
  Settings a; settingsDefaults(a, FS);
  SettingsStore st; st.init(a);
  const Settings &held = st.active();        // what an in-progress ISR would see
  Settings b = a; b.fuzzDrive = 99.0f;
  st.publish(b);
  CHECK(held.fuzzDrive == 50.0f);            // in-flight reader untouched
  CHECK(st.active().fuzzDrive == 99.0f);     // next sample sees the new value
  CHECK(&st.active() != &held);
  CHECK(st.generation() == 1);
  Settings c = b; c.fuzzDrive = 10.0f;
  st.publish(c);
  CHECK(st.active().fuzzDrive == 10.0f && &st.active() == &held);   // buffer reused
}

// dsp
static void writeWav(const char *path, const std::vector<float> &x) {
  FILE *fp = std::fopen(path, "wb");
  if (!fp) return;
  auto w32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, fp); };
  auto w16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, fp); };
  uint32_t dataBytes = (uint32_t)x.size() * 2;
  std::fwrite("RIFF", 1, 4, fp); w32(36 + dataBytes); std::fwrite("WAVEfmt ", 1, 8, fp);
  w32(16); w16(1); w16(1); w32((uint32_t)FS); w32((uint32_t)FS * 2); w16(2); w16(16);
  std::fwrite("data", 1, 4, fp); w32(dataBytes);
  for (float v : x) { int16_t s = (int16_t)std::lround(std::fmax(-1.f, std::fmin(1.f, v / 2048.f)) * 32767); w16((uint16_t)s); }
  std::fclose(fp);
}

// 220 Hz tone, level jumps 1.0 <-> 0.2 at peaks. returns biggest jump vs normal
static float clickTest(float k, std::vector<float> *out) {
  Settings s; settingsDefaults(s, FS);
  s.gateEnabled = 0; s.cutoffHz = 5500.0f; settingsFinalize(s, FS);
  DspState d; dspReset(d, s);
  float prev = 0, maxJump = 0, baseline = 0;
  int changes = 0;
  const int N = (int)FS * 2;
  for (int n = 0; n < N; n++) {
    float x = 600.0f * std::sin(2.0f * (float)M_PI * 220.0f * n / FS);
    bool atPeak = x > 599.0f;
    if (atPeak && n > (changes + 1) * (N / 5)) { s.outLevel = (s.outLevel > 0.5f) ? 0.2f : 1.0f; changes++; }
    float y = dspProcess(d, s, x, k);
    float jump = std::fabs(y - prev);
    if (n > 200 && n < N / 5) baseline = std::fmax(baseline, jump);
    if (n > N / 5) maxJump = std::fmax(maxJump, jump);
    prev = y;
    if (out) out->push_back(y);
  }
  return maxJump / baseline;   // 1.0 = no worse than the tone itself
}

static void testDsp() {
  SECTION("DSP: smoothing removes clicks");
  std::vector<float> raw, smooth;
  float kOn = smoothingCoeff(8.0f, FS);
  float rawRatio = clickTest(1.0f, &raw);
  float smoothRatio = clickTest(kOn, &smooth);
  std::printf("  biggest jump vs. normal tone: unsmoothed %.2fx, smoothed %.2fx\n",
              rawRatio, smoothRatio);
  CHECK(rawRatio > 3.0f);
  CHECK(smoothRatio < 1.2f);
  writeWav("click_unsmoothed.wav", raw);
  writeWav("click_smoothed.wav", smooth);

  SECTION("DSP: smoother settles within 5 time constants");
  Smoother sm{0.0f};
  int steps = (int)(5 * 0.008f * FS);     // 5 * 8 ms
  for (int n = 0; n < steps; n++) sm.step(1.0f, kOn);
  CHECK(sm.v > 0.99f && sm.v <= 1.0f);

  SECTION("DSP: output stays finite and bounded at every extreme setting");
  bool ok = true;
  for (int mode = 0; mode < MODE_COUNT; mode++) {
    for (int corner = 0; corner < 2; corner++) {
      Settings s; settingsDefaults(s, FS);
      for (size_t i = 0; i < NUM_PARAMS; i++)
        applyParam(s, &PARAMS[i], corner ? PARAMS[i].maxV : PARAMS[i].minV);
      s.mode = mode; s.gateEnabled = 0;
      settingsFinalize(s, FS);
      DspState d; dspReset(d, s);
      for (int n = 0; n < 24000; n++) {
        float x = 2047.0f * std::sin(2.0f * (float)M_PI * 330.0f * n / FS);
        float y = dspProcess(d, s, x, kOn);
        if (!std::isfinite(y) || std::fabs(y) > 2047.0f * 40 * 2) ok = false;
      }
    }
  }
  CHECK(ok);

  SECTION("DSP: delay 600 ms echo and feedback");
  {
    Settings s; settingsDefaults(s, FS);
    s.mode = 4;
    DspState d; dspReset(d, s);
    float initial = delayProcess(d, 1000.0f);
    CHECK(std::fabs(initial - 650.0f) < 0.01f);
    for (int n = 1; n < DELAY_SAMPLES; ++n) delayProcess(d, 0.0f);
    float firstEcho = delayProcess(d, 0.0f);
    CHECK(std::fabs(firstEcho - 350.0f) < 0.01f);
    for (int n = 1; n < DELAY_SAMPLES; ++n) delayProcess(d, 0.0f);
    float secondEcho = delayProcess(d, 0.0f);
    CHECK(std::fabs(secondEcho - 140.0f) < 0.01f);
  }

  SECTION("DSP: entering delay never replays stale ring data");
  {
    Settings s; settingsDefaults(s, FS);
    s.mode = 4; s.gateEnabled = 0;
    DspState d; dspReset(d, s);
    for (int n = 0; n < DELAY_SAMPLES + 100; ++n) dspProcess(d, s, 700.0f, kOn);
    s.mode = 0;
    dspProcess(d, s, 0.0f, kOn);
    s.mode = 4;
    dspProcess(d, s, 0.0f, kOn);
    CHECK(d.delayFilled == 1);
    CHECK(d.delayBuffer[0] == 0);
  }

  SECTION("DSP: gate closes on silence, passes when disabled");
  {
    Settings s; settingsDefaults(s, FS);
    DspState d; dspReset(d, s);
    for (int n = 0; n < 12000; n++) dspProcess(d, s, 300.0f * std::sin(0.1f * n), kOn);
    CHECK(d.gateIsOpen);
    float y = 0;
    for (int n = 0; n < 48000; n++) y = dspProcess(d, s, 5.0f * std::sin(0.1f * n), kOn);
    CHECK(!d.gateIsOpen && std::fabs(y) < 1.0f);
    s.gateEnabled = 0;
    float peak = 0;
    for (int n = 0; n < 24000; n++) peak = std::fmax(peak, std::fabs(dspProcess(d, s, 5.0f * std::sin(0.1f * n), kOn)));
    CHECK(peak > 3.0f);
  }
}

// presets
struct RamStorage : PresetStorage {
  std::vector<uint8_t> mem;
  int writes = 0;
  explicit RamStorage(int n) : mem(n, 0xFF) {}          // blank flash reads 0xFF
  uint8_t read(int a) override { return mem.at(a); }
  void write(int a, uint8_t v) override { if (mem.at(a) != v) { mem[a] = v; writes++; } }
  int size() const override { return (int)mem.size(); }
};

static void testPresets() {
  SECTION("Presets: save/load round trip");
  RamStorage st(8192);
  Settings a; settingsDefaults(a, FS);
  a.mode = 3; a.fuzzDrive = 123.5f; a.cutoffHz = 1500.0f; a.gateEnabled = 0;
  settingsFinalize(a, FS);
  CHECK(presetSave(st, 2, a) == PRESET_OK);
  Settings b; settingsDefaults(b, FS);
  CHECK(presetLoad(st, 2, b, FS) == PRESET_OK);
  CHECK(b.mode == 3 && b.fuzzDrive == 123.5f && b.cutoffHz == 1500.0f && b.gateEnabled == 0);
  CHECK(b.lpfAlpha == a.lpfAlpha);                      // derived field recomputed

  SECTION("Presets: blank, bad slot, other slots untouched");
  Settings c; settingsDefaults(c, FS); Settings c0 = c;
  CHECK(presetLoad(st, 0, c, FS) == PRESET_EMPTY);
  CHECK(std::memcmp(&c, &c0, sizeof c) == 0);           // failure leaves settings alone
  CHECK(presetLoad(st, 4, c, FS) == PRESET_BAD_SLOT);
  CHECK(presetLoad(st, -1, c, FS) == PRESET_BAD_SLOT);
  CHECK(presetSave(st, 9, a) == PRESET_BAD_SLOT);

  SECTION("Presets: every single byte corruption is detected");
  {
    int base = PRESET_BASE + 2 * PRESET_SLOT_SIZE;
    int recLen = 4 + 4 * (int)NUM_PARAMS + 2;
    int detected = 0;
    for (int i = 0; i < recLen; i++) {
      for (int bit = 0; bit < 8; bit++) {
        RamStorage t = st;
        t.mem[base + i] ^= (uint8_t)(1 << bit);
        Settings d; settingsDefaults(d, FS); Settings d0 = d;
        PresetResult r = presetLoad(t, 2, d, FS);
        if (r != PRESET_OK && std::memcmp(&d, &d0, sizeof d) == 0) detected++;
      }
    }
    std::printf("  %d of %d single-bit flips detected\n", detected, recLen * 8);
    CHECK(detected == recLen * 8);
  }

  SECTION("Presets: CRC-valid but OOR values get clamped");
  {
    RamStorage t(8192);
    Settings w; settingsDefaults(w, FS);
    w.fuzzDrive = 5000.0f;                                // bypass applyParam on purpose
    CHECK(presetSave(t, 1, w) == PRESET_OK);
    Settings r; settingsDefaults(r, FS);
    CHECK(presetLoad(t, 1, r, FS) == PRESET_OK && r.fuzzDrive == 200.0f);
    Settings nanS = w; nanS.cutoffHz = NAN;
    CHECK(presetSave(t, 1, nanS) == PRESET_OK);
    Settings r2; settingsDefaults(r2, FS);
    CHECK(presetLoad(t, 1, r2, FS) == PRESET_CORRUPT);
  }

  SECTION("Presets: boot slot record");
  {
    RamStorage t(8192);
    CHECK(presetGetBootSlot(t) == -1);                    // blank
    CHECK(presetSetBootSlot(t, 3) && presetGetBootSlot(t) == 3);
    t.mem[PRESET_BOOT_ADDR + 2] ^= 0x01;                  // corrupt it
    CHECK(presetGetBootSlot(t) == -1);
    CHECK(!presetSetBootSlot(t, 7));
  }

  SECTION("Presets: re saving identical values writes nothing");
  {
    RamStorage t(8192);
    Settings w; settingsDefaults(w, FS);
    presetSave(t, 0, w);
    int before = t.writes;
    presetSave(t, 0, w);
    CHECK(t.writes == before);
  }

  SECTION("Presets: storage too small is refused");
  {
    RamStorage tiny(100);
    Settings w; settingsDefaults(w, FS);
    CHECK(presetSave(tiny, 0, w) == PRESET_NO_SPACE);
  }

  SECTION("Presets: OSC commands");
  {
    Settings w; settingsDefaults(w, FS);
    OscMessage m;
    Pkt q; q.str("/pedal/preset/save"); q.str(",i"); q.i32(1);
    oscParse(q.b.data(), q.b.size(), m);
    ControlResult r = handleMessage(w, m, FS);
    CHECK(r.kind == CTRL_PRESET_SAVE && r.slot == 1);
    Pkt q2; q2.str("/pedal/preset/load"); q2.str(",f"); q2.f32(2.0f);
    oscParse(q2.b.data(), q2.b.size(), m);
    r = handleMessage(w, m, FS);
    CHECK(r.kind == CTRL_PRESET_LOAD && r.slot == 2);
    Pkt q3; q3.str("/pedal/preset/load"); q3.str(",");
    oscParse(q3.b.data(), q3.b.size(), m);
    CHECK(handleMessage(w, m, FS).kind == CTRL_BAD_ARGS);
  }
}

int main() {
  testOscParse();
  testParams();
  testControl();
  testStore();
  testDsp();
  testPresets();
  std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
