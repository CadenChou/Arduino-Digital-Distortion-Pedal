#include "presets.h"
#include <string.h>

static const int REC_HEADER = 4;

static int slotAddr(int slot) { return PRESET_BASE + slot * PRESET_SLOT_SIZE; }

uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static bool layoutFits(PresetStorage &st) {
  size_t rec = REC_HEADER + 4 * NUM_PARAMS + 2;
  return rec <= (size_t)PRESET_SLOT_SIZE &&
         slotAddr(NUM_PRESETS) <= st.size();
}

PresetResult presetSave(PresetStorage &st, int slot, const Settings &s) {
  if (slot < 0 || slot >= NUM_PRESETS) return PRESET_BAD_SLOT;
  if (!layoutFits(st)) return PRESET_NO_SPACE;

  uint8_t rec[PRESET_SLOT_SIZE];
  memset(rec, 0, sizeof rec);
  rec[0] = 'P'; rec[1] = 'R'; rec[2] = PRESET_VERSION; rec[3] = (uint8_t)NUM_PARAMS;
  for (size_t i = 0; i < NUM_PARAMS; i++) {
    float v = readParam(s, &PARAMS[i]);
    memcpy(rec + REC_HEADER + 4 * i, &v, 4);
  }
  size_t body = REC_HEADER + 4 * NUM_PARAMS;
  uint16_t crc = crc16(rec, body);
  rec[body] = (uint8_t)(crc & 0xFF);
  rec[body + 1] = (uint8_t)(crc >> 8);

  int base = slotAddr(slot);
  for (size_t i = 0; i < body + 2; i++) st.write(base + (int)i, rec[i]);
  return PRESET_OK;
}

PresetResult presetLoad(PresetStorage &st, int slot, Settings &out, float fs) {
  if (slot < 0 || slot >= NUM_PRESETS) return PRESET_BAD_SLOT;

  if (!layoutFits(st)) return PRESET_NO_SPACE;

  uint8_t rec[PRESET_SLOT_SIZE];
  int base = slotAddr(slot);
  size_t body = REC_HEADER + 4 * NUM_PARAMS;
  for (size_t i = 0; i < body + 2; i++) rec[i] = st.read(base + (int)i);

  if (rec[0] != 'P' || rec[1] != 'R') return PRESET_EMPTY;
  if (rec[2] != PRESET_VERSION || rec[3] != (uint8_t)NUM_PARAMS) return PRESET_CORRUPT;

  uint16_t stored = (uint16_t)rec[body] | ((uint16_t)rec[body + 1] << 8);
  if (crc16(rec, body) != stored) return PRESET_CORRUPT;

  Settings tmp = out;
  for (size_t i = 0; i < NUM_PARAMS; i++) {
    float v;
    memcpy(&v, rec + REC_HEADER + 4 * i, 4);
    if (applyParam(tmp, &PARAMS[i], v) == SET_BAD_VALUE) return PRESET_CORRUPT;
  }
  settingsFinalize(tmp, fs);
  out = tmp;
  return PRESET_OK;
}

bool presetSetBootSlot(PresetStorage &st, int slot) {
  if (slot < 0 || slot >= NUM_PRESETS || st.size() < PRESET_BASE) return false;
  uint8_t r[4] = {'B', 'T', (uint8_t)slot, (uint8_t)~slot};
  
  for (int i = 0; i < 4; i++) st.write(PRESET_BOOT_ADDR + i, r[i]);
  return true;
}

int presetGetBootSlot(PresetStorage &st) {
  if (st.size() < PRESET_BASE) return -1;
  uint8_t r[4];
  for (int i = 0; i < 4; i++) r[i] = st.read(PRESET_BOOT_ADDR + i);
  if (r[0] != 'B' || r[1] != 'T') return -1;
  if ((uint8_t)~r[2] != r[3] || r[2] >= NUM_PRESETS) return -1;
  return r[2];
}

const char *presetResultName(PresetResult r) {
  switch (r) {
    case PRESET_OK: return "ok";
    case PRESET_BAD_SLOT: return "bad slot";
    case PRESET_EMPTY: return "empty slot";
    case PRESET_CORRUPT: return "corrupt (CRC/version/value)";
    case PRESET_NO_SPACE: return "storage too small";
  }
  return "?";
}
