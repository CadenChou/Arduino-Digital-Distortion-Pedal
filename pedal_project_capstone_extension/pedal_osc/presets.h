#pragma once
#include <stdint.h>
#include <stddef.h>
#include "params.h"

const int NUM_PRESETS = 4;

// eeprom on the board, a ram array in for the tests
class PresetStorage {
 public:
  virtual ~PresetStorage() {}
  virtual uint8_t read(int addr) = 0;
  virtual void write(int addr, uint8_t value) = 0;
  virtual int size() const = 0;
};

// boot record at 0: 'B' 'T' slot ~slot
// preset at 16 + 96*slot: 'P' 'R' version count, floats in PARAMS order, crc16
const int PRESET_BOOT_ADDR = 0;
const int PRESET_BASE      = 16;
const int PRESET_SLOT_SIZE = 96;
const uint8_t PRESET_VERSION = 3;

enum PresetResult {
  PRESET_OK = 0,
  PRESET_BAD_SLOT,      // slot outside 0..NUM_PRESETS-1
  PRESET_EMPTY,         // nothing saved there 
  PRESET_CORRUPT,       // version/count mismatch, CRC mismatch, or NaN value
  PRESET_NO_SPACE,      // storage too small for the layout
};

PresetResult presetSave(PresetStorage &st, int slot, const Settings &s);

// out is left alone if loading fails
PresetResult presetLoad(PresetStorage &st, int slot, Settings &out, float sampleRateHz);

bool presetSetBootSlot(PresetStorage &st, int slot);
int  presetGetBootSlot(PresetStorage &st);   // -1 if none or invalid

uint16_t crc16(const uint8_t *data, size_t len); 

const char *presetResultName(PresetResult r);
