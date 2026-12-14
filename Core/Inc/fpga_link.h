#pragma once
#include "umh_protocol.h"
enum { SPI_STATUS, TX_FULL, TX_PHASE, TX_RGB, TX_STOP, MOD_CTRL, MOD_FEED, MIC_CTRL, READ_MIC };
enum {
  CREDIT = 1,
  RUNNING = 2,
  MODULATING = 4,
  PLL_LOCK = 8,
  AWAKE = 16,
  OVERFLOW = 32,
  DONE = 64,
  UNDERRUN = 128
};
typedef struct {
  uint8_t flags, ready;
  uint16_t fill;
  uint32_t time_us;
} link_status_t;
extern link_status_t link_status;
// Only called by rt_engine. Destination includes a 12-byte status prefix.
bool transact(uint8_t op, uint8_t flags, const void *src, unsigned bytes, uint8_t *destination);
bool credit(void);
bool sense_start(const sense_t *cfg);
bool sense_read(unsigned base, unsigned count, unsigned stride, uint8_t *destination);
