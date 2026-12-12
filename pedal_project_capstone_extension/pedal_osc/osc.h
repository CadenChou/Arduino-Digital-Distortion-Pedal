// small osc parser/writer, no bundles. types: i, f, T, F
#pragma once
#include <stdint.h>
#include <stddef.h>

const int OSC_MAX_ARGS = 4;

struct OscArg {
  char type;     
  int32_t i;     
  float f;       
};

struct OscMessage {
  const char *address;          // points to packet buffer
  char types[OSC_MAX_ARGS + 1];
  int argc;
  OscArg args[OSC_MAX_ARGS];
};

enum OscError {
  OSC_OK = 0,
  OSC_TOO_SHORT,
  OSC_MISALIGNED,            // length not a multiple of 4
  OSC_BUNDLE_UNSUPPORTED,
  OSC_BAD_ADDRESS,           // no leading '/', or not NUL-terminated
  OSC_BAD_TYPETAG,           // missing ',' or not NUL-terminated
  OSC_TOO_MANY_ARGS,

  OSC_UNSUPPORTED_TYPE,
  OSC_TRUNCATED,             // type tags promise more bytes than exist
  OSC_TRAILING_BYTES,        // extra data after the last argument
};

OscError oscParse(const uint8_t *buf, size_t len, OscMessage &out);
const char *oscErrorName(OscError e);

// types like "fi" (can be "") so returns bytes written, 0 if it doesn't fit
size_t oscWriteArgs(uint8_t *buf, size_t cap, const char *address,
                    const char *types, const OscArg *args);

// zero or one arg. type is 'f', 'i', or 0
size_t oscWrite(uint8_t *buf, size_t cap, const char *address,
                char type, float f, int32_t i);
