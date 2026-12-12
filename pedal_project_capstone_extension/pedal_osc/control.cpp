#include "control.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

ControlResult handleMessage(Settings &w, const OscMessage &m, float fs) {
  ControlResult r = {CTRL_UNKNOWN_ADDRESS, nullptr, false, -1};
  if (!m.address) return r;
  if (strcmp(m.address, "/pedal/hello") == 0) { r.kind = CTRL_HELLO; return r; }
  if (strcmp(m.address, "/pedal/get") == 0)   { r.kind = CTRL_DUMP;  return r; }
  if (strcmp(m.address, "/pedal/stats") == 0) { r.kind = CTRL_STATS; return r; }

  if (strcmp(m.address, "/pedal/ping") == 0) {

    if (m.argc != 1) { r.kind = CTRL_BAD_ARGS; return r; }
    r.kind = CTRL_PING;
    r.slot = m.args[0].i;
    return r;
  }

  bool isSave = strcmp(m.address, "/pedal/preset/save") == 0;
  bool isLoad = strcmp(m.address, "/pedal/preset/load") == 0;
  if (isSave || isLoad) {
    if (m.argc != 1) { r.kind = CTRL_BAD_ARGS; return r; }
    float f = m.args[0].f;
    if (!__builtin_isfinite(f)) { r.kind = CTRL_BAD_VALUE; return r; }
    r.slot = (int)floorf(f + 0.5f);
    r.kind = isSave ? CTRL_PRESET_SAVE : CTRL_PRESET_LOAD;
    return r;
  }

  const ParamDef *p = findParam(m.address);
  if (!p) return r;
  if (m.argc != 1) { r.kind = CTRL_BAD_ARGS; return r; }

  SetResult sr = applyParam(w, p, m.args[0].f);
  if (sr == SET_BAD_VALUE) { r.kind = CTRL_BAD_VALUE; return r; }
  r.otherFieldAdjusted = settingsFinalize(w, fs);
  r.kind = (sr == SET_CLAMPED) ? CTRL_SET_CLAMPED : CTRL_SET;
  r.param = p;
  return r;
}

bool parseTextCommand(char *line, OscMessage &m) {
  
  m.address = nullptr; m.argc = 0; m.types[0] = '\0';
  char *addr = strtok(line, " \t\r\n");
  if (!addr || addr[0] != '/') return false;

  m.address = addr;
  char *val = strtok(nullptr, " \t\r\n");
  if (val) {
    char *end = nullptr;
    float f = strtof(val, &end);
    if (end == val || *end != '\0') return false;   // "abc", "12x"
    if (strtok(nullptr, " \t\r\n")) return false;   // more than one value
    m.argc = 1;
    m.args[0].type = 'f'; m.args[0].f = f; m.args[0].i = (int32_t)f;
    m.types[0] = 'f'; m.types[1] = '\0';
  }
  return true;
}

const char *controlKindName(ControlKind k) {
  switch (k) {
    case CTRL_SET: return "set";
    case CTRL_SET_CLAMPED: return "set (clamped)";
    case CTRL_HELLO: return "hello";
    case CTRL_DUMP: return "dump";
    case CTRL_STATS: return "stats";
    case CTRL_PRESET_SAVE: return "preset save";
    case CTRL_PRESET_LOAD: return "preset load";
    case CTRL_PING: return "ping";
    case CTRL_UNKNOWN_ADDRESS: return "unknown address";
    case CTRL_BAD_ARGS: return "wrong number of args";
    case CTRL_BAD_VALUE: return "bad value (NaN/inf)";
  }
  return "?";
}
