// turns an OSC message (from wifi or a serial command) into a settings change
#pragma once
#include "osc.h"
#include "params.h"

enum ControlKind {
  CTRL_SET,             // value accepted as is
  CTRL_SET_CLAMPED,     // value accepted but clamped into range
  CTRL_HELLO,           // /pedal/hello  -> register client + send full state
  CTRL_DUMP,            // /pedal/get    -> send full state
  CTRL_STATS,           // /pedal/stats  -> send total packets received
  CTRL_PRESET_SAVE,     // /pedal/preset/save i  -> slot in ControlResult::slot
  CTRL_PRESET_LOAD,     // /pedal/preset/load i
  CTRL_PING,            // /pedal/ping i -> latency probe; seq in ControlResult::slot
  CTRL_UNKNOWN_ADDRESS,
  CTRL_BAD_ARGS,        // wrong number of arguments
  CTRL_BAD_VALUE,       // NaN / inf
};

struct ControlResult {
  ControlKind kind;
  const ParamDef *param;   // set for CTRL_SET or CTRL_SET_CLAMPED
  bool otherFieldAdjusted; // finalize changed another field 
  int slot;                // preset slot, or ping sequence number
};

// applies m to working, caller publishes
ControlResult handleMessage(Settings &working, const OscMessage &m, float sampleRateHz);

// parses "/pedal/fuzz/drive 30" or "/pedal/get" and modifies line
bool parseTextCommand(char *line, OscMessage &out);

const char *controlKindName(ControlKind k);
