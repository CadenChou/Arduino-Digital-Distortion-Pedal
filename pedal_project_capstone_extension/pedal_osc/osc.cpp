#include "osc.h"
#include <string.h>

static inline size_t pad4(size_t n) { return (n + 3) & ~(size_t)3; }

static inline uint32_t readBE32(const uint8_t *p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |

         ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}
static inline void writeBE32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
  p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}

OscError oscParse(const uint8_t *buf, size_t len, OscMessage &m) {
  m.address = nullptr; m.argc = 0; m.types[0] = '\0';
  if (!buf || len < 4) return OSC_TOO_SHORT;
  if (len % 4 != 0) return OSC_MISALIGNED;

  if (buf[0] == '#') return OSC_BUNDLE_UNSUPPORTED;
  if (buf[0] != '/') return OSC_BAD_ADDRESS;

  // address, padded to 4
  const uint8_t *nul = (const uint8_t *)memchr(buf, 0, len);
  if (!nul) return OSC_BAD_ADDRESS;
  size_t pos = pad4((size_t)(nul - buf) + 1);

  m.address = (const char *)buf;
  if (pos == len) return OSC_OK;   // no type tags is no args

  // type tags, padded to 4
  if (buf[pos] != ',') return OSC_BAD_TYPETAG;
  const uint8_t *tnul = (const uint8_t *)memchr(buf + pos, 0, len - pos);
  if (!tnul) return OSC_BAD_TYPETAG;
  size_t tagStrLen = (size_t)(tnul - (buf + pos));   

  size_t ntags = tagStrLen - 1;
  if (ntags > (size_t)OSC_MAX_ARGS) return OSC_TOO_MANY_ARGS;
  const char *tags = (const char *)buf + pos + 1;
  pos += pad4(tagStrLen + 1);

  for (size_t t = 0; t < ntags; t++) {
    OscArg &a = m.args[t];
    a.type = tags[t]; a.i = 0; a.f = 0.0f;
    switch (tags[t]) {
      case 'i':
        if (pos + 4 > len) return OSC_TRUNCATED;
        a.i = (int32_t)readBE32(buf + pos); a.f = (float)a.i; pos += 4;
        break;

      case 'f': {
        if (pos + 4 > len) return OSC_TRUNCATED;
        uint32_t bits = readBE32(buf + pos);
        memcpy(&a.f, &bits, 4); a.i = (int32_t)a.f; pos += 4;
        break;
      }
      case 'T': a.i = 1; a.f = 1.0f; break;
      case 'F': break;

      default: return OSC_UNSUPPORTED_TYPE;
    }
    m.types[t] = tags[t];
  }
  m.types[ntags] = '\0';
  if (pos != len) return OSC_TRAILING_BYTES;
  m.argc = (int)ntags;
  return OSC_OK;
}

size_t oscWriteArgs(uint8_t *buf, size_t cap, const char *address,
                    const char *types, const OscArg *args) {
  if (!buf || !address || !types) return 0;
  size_t alen = strlen(address);
  size_t ntags = strlen(types);
  if (ntags > (size_t)OSC_MAX_ARGS) return 0;
  for (size_t t = 0; t < ntags; t++)
    if (types[t] != 'f' && types[t] != 'i') return 0;

  size_t need = pad4(alen + 1) + pad4(ntags + 2) + 4 * ntags;
  if (need > cap) return 0;
  memset(buf, 0, need);
  memcpy(buf, address, alen);
  size_t pos = pad4(alen + 1);
  buf[pos] = ',';
  memcpy(buf + pos + 1, types, ntags);
  pos += pad4(ntags + 2);
  for (size_t t = 0; t < ntags; t++, pos += 4) {
    if (types[t] == 'f') { uint32_t bits; memcpy(&bits, &args[t].f, 4); writeBE32(buf + pos, bits); }
    else                 { writeBE32(buf + pos, (uint32_t)args[t].i); }
  }
  return need;
}

size_t oscWrite(uint8_t *buf, size_t cap, const char *address,
                char type, float f, int32_t i) {
  OscArg a; a.type = type; a.f = f; a.i = i;
  
  char types[2] = {type, '\0'};
  return oscWriteArgs(buf, cap, address, types, &a);
}

const char *oscErrorName(OscError e) {
  switch (e) {
    case OSC_OK: return "ok";
    case OSC_TOO_SHORT: return "too short";
    case OSC_MISALIGNED: return "length not multiple of 4";
    case OSC_BUNDLE_UNSUPPORTED: return "bundles unsupported";
    case OSC_BAD_ADDRESS: return "bad address";
    case OSC_BAD_TYPETAG: return "bad type tags";
    case OSC_TOO_MANY_ARGS: return "too many args";
    case OSC_UNSUPPORTED_TYPE: return "unsupported arg type";
    case OSC_TRUNCATED: return "truncated args";
    case OSC_TRAILING_BYTES: return "trailing bytes";
  }
  return "?";
}
