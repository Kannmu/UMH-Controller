#include "umh_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
  const header_t bad = {V8_MAGIC, SEQ_WRITE, 0, 25, PAYLOAD + 1, 0};
  packet_t feed = {.h = {V8_MAGIC, DIRECT, 0, 26, PAYLOAD, NO_ACK}};
  const header_t stop = {V8_MAGIC, SEQ_PLAY, 0, 27, 0, WAIT_SYNC};
  for (unsigned i = 0; i < PAYLOAD; i++)
    feed.data[i] = i;
  uint8_t wire[3 + sizeof bad + sizeof feed + sizeof stop] = {0, 0x4d, 0x4d};
  memcpy(wire + 3, &bad, sizeof bad);
  memcpy(wire + 3 + sizeof bad, &feed, sizeof feed);
  memcpy(wire + sizeof wire - sizeof stop, &stop, sizeof stop);
  for (unsigned fragment = 1; fragment <= 64; fragment++) {
    packet_t p;
    unsigned used = 0, frames = 0;
    for (unsigned i = 0; i < sizeof wire;) {
      unsigned n = sizeof wire - i;
      if (n > fragment)
        n = fragment;
      bool ready;
      unsigned consumed = v8_parse(&p, &used, wire + i, n, &ready);
      assert(consumed && consumed <= n);
      i += consumed;
      if (ready) {
        if (!frames)
          assert(!memcmp(&p, &feed, sizeof feed));
        else
          assert(!memcmp(&p.h, &stop, sizeof stop));
        frames++;
      }
    }
    assert(!used && frames == 2);
  }
  puts("PASS v8 CDC fragments 1..64, invalid headers, concatenation and full payload");
}
