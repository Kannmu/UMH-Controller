#pragma once
#include <stdint.h>
typedef enum {
  UMH_SYNC_VALID = 1u << 0,
  UMH_SYNC_FRESH = 1u << 1,
  UMH_SYNC_OVERCAPTURE = 1u << 2,
  UMH_SYNC_INPUT_HIGH = 1u << 3
} umh_sync_flag_t;

typedef struct {
  uint64_t device_time_us;
  uint32_t edge_tick_us;
  uint32_t flags;
} umh_sync_status_t;

_Static_assert(sizeof(umh_sync_status_t) == 16u, "sync status wire size");

void system_time_init(void);
uint32_t system_capture(void);
uint64_t system_time_us(void);
void system_sync_set_monitor(uint8_t enabled);
void system_sync_snapshot(umh_sync_status_t *snapshot);
