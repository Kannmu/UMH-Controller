#include "umh_protocol.h"
#include <string.h>

// Consume at most one frame. A header can straddle any CDC OUT boundary.
// The caller retains the unread suffix in the endpoint slot.
unsigned v8_parse(packet_t *packet, unsigned *used, const uint8_t *data, unsigned bytes, bool *ready)
{
  uint8_t *b = (uint8_t *)packet;
  unsigned i = 0;
  *ready = false;
  while (i < bytes) {
    if (*used < sizeof(header_t)) {
      uint8_t v = data[i++];
      if (!*used && v != (V8_MAGIC & 255))
        continue;
      if (*used == 1 && v != (V8_MAGIC >> 8)) {
        *used = v == (V8_MAGIC & 255);
        continue;
      }
      b[(*used)++] = v;
      if (*used < sizeof(header_t))
        continue;
      if (packet->h.bytes > PAYLOAD || packet->h.result || packet->h.reserved) {
        *used = 0;
        continue;
      }
    }
    unsigned left = sizeof(header_t) + packet->h.bytes - *used;
    unsigned n = bytes - i < left ? bytes - i : left;
    memcpy(b + *used, data + i, n);
    i += n;
    *used += n;
    if (n == left) {
      *ready = true;
      *used = 0;
      break;
    }
  }
  return i;
}
