#ifndef CARRIER_SYNC_TRACKER_H
#define CARRIER_SYNC_TRACKER_H

#include <stdint.h>

#define UMH_CARRIER_SYNC_REFERENCE_HZ 1000u
#define UMH_CARRIER_SYNC_PERIOD_US (1000000u / UMH_CARRIER_SYNC_REFERENCE_HZ)
#define UMH_CARRIER_SYNC_TIMER_HZ 42500000u
#define UMH_CARRIER_SYNC_PERIOD_TICKS (UMH_CARRIER_SYNC_TIMER_HZ / UMH_CARRIER_SYNC_REFERENCE_HZ)
#define UMH_CARRIER_SYNC_LOSS_US 4500u
#define UMH_CARRIER_SYNC_ACQUIRE_PERIODS 32u

#define UMH_CARRIER_SYNC_TRACKING (1u << 0)
#define UMH_CARRIER_SYNC_LOSS_LATCHED (1u << 1)

typedef struct {
  uint32_t last_us;
  uint32_t phase_numerator, phase_per_tick;
  int32_t drift_ticks_q16;
  int32_t phase_rate_per_us;
  uint32_t losses;
  uint16_t last_ticks;
  uint8_t flags;
  uint8_t have_edge;
  uint8_t consecutive;
  uint8_t recovered_gap;
} umh_carrier_tracker_t;

void carrier_tracker_arm(umh_carrier_tracker_t *tracker);
void carrier_tracker_poll(umh_carrier_tracker_t *tracker, uint32_t now_us);
void carrier_tracker_edge(umh_carrier_tracker_t *tracker, uint16_t ticks, uint32_t now_us);
uint8_t carrier_tracker_delay(const umh_carrier_tracker_t *tracker, uint32_t now_us);
int32_t carrier_tracker_drift_ppb(const umh_carrier_tracker_t *tracker);
uint32_t carrier_tracker_age(const umh_carrier_tracker_t *tracker, uint32_t now_us);

#endif
