#include "carrier_sync_tracker.h"
#include <string.h>
#include "device_profile.h"

// Fixed phase denominator; scale the timer-tick numerator once per arm.
#define PHASE_NUM_PER_TICK (512u * 4096u)
#define PHASE_DEN_PER_STEP (2125u * 4096u)
#define PHASE_NUM_PER_TURN (256u * PHASE_DEN_PER_STEP)
#define MAX_ERROR_TICKS 64
#define MAX_EDGE_GAP 4u

_Static_assert(PHASE_NUM_PER_TURN + MAX_EDGE_GAP * MAX_ERROR_TICKS * PHASE_NUM_PER_TICK * 11ull / 10 < UINT32_MAX,
               "one edge correction must fit in uint32_t");

static uint32_t phase_add(uint32_t phase, int32_t delta)
{
  if (delta >= 0) {
    phase += (uint32_t)delta;
    return phase >= PHASE_NUM_PER_TURN ? phase - PHASE_NUM_PER_TURN : phase;
  }
  return phase >= (uint32_t)-delta ? phase - (uint32_t)-delta :
                                    phase + PHASE_NUM_PER_TURN - (uint32_t)-delta;
}

static void start_at(umh_carrier_tracker_t *tracker, uint16_t ticks, uint32_t now_us)
{
  tracker->have_edge = 1u;
  tracker->last_ticks = ticks;
  tracker->last_us = now_us;
  tracker->consecutive = 0u;
  tracker->recovered_gap = 0u;
  tracker->phase_numerator = 0u;
  tracker->drift_ticks_q16 = 0;
  tracker->phase_rate_per_us = 0;
}

static void latch_loss(umh_carrier_tracker_t *tracker)
{
  tracker->flags = UMH_CARRIER_SYNC_LOSS_LATCHED;
  if (tracker->losses != UINT32_MAX) ++tracker->losses;
}

void carrier_tracker_arm(umh_carrier_tracker_t *tracker)
{
  uint32_t losses = tracker->losses;
  memset(tracker, 0, sizeof(*tracker));
  tracker->losses = losses;
  tracker->phase_per_tick = ((uint64_t)PHASE_NUM_PER_TICK * carrier_hz + NOMINAL_HZ / 2) / NOMINAL_HZ;
}

uint32_t carrier_tracker_age(const umh_carrier_tracker_t *tracker, uint32_t now_us)
{
  return tracker->have_edge != 0u ? now_us - tracker->last_us : UINT32_MAX;
}

void carrier_tracker_poll(umh_carrier_tracker_t *tracker, uint32_t now_us)
{
  if (tracker->have_edge == 0u || (tracker->flags & UMH_CARRIER_SYNC_LOSS_LATCHED) != 0u ||
      carrier_tracker_age(tracker, now_us) < UMH_CARRIER_SYNC_LOSS_US) return;
  if ((tracker->flags & UMH_CARRIER_SYNC_TRACKING) != 0u) latch_loss(tracker);
  else tracker->have_edge = 0u;
}

void carrier_tracker_edge(umh_carrier_tracker_t *tracker, uint16_t ticks, uint32_t now_us)
{
  uint32_t elapsed, periods;
  uint16_t difference;
  int32_t error, limit, sample_q16;

  carrier_tracker_poll(tracker, now_us);
  if ((tracker->flags & UMH_CARRIER_SYNC_LOSS_LATCHED) != 0u) return;
  if (tracker->have_edge == 0u) {
    start_at(tracker, ticks, now_us);
    return;
  }
  elapsed = now_us - tracker->last_us;
  periods = (elapsed + UMH_CARRIER_SYNC_PERIOD_US / 2u) / UMH_CARRIER_SYNC_PERIOD_US;
  if (periods == 0u) return;

  /* The coarse clock resolves wraps; only the hardware latch measures phase. */
  difference = (uint16_t)(ticks - tracker->last_ticks - periods * UMH_CARRIER_SYNC_PERIOD_TICKS);
  error = difference > INT16_MAX ? (int32_t)difference - 65536 : (int32_t)difference;
  limit = (int32_t)periods * MAX_ERROR_TICKS;
  if (periods > MAX_EDGE_GAP || error < -limit || error > limit) {
    if (tracker->flags == 0u) start_at(tracker, ticks, now_us);
    return;
  }
  if (periods != 1u) {
    if (tracker->flags == 0u) {
      start_at(tracker, ticks, now_us);
      return;
    }
    if (tracker->recovered_gap != 0u) {
      latch_loss(tracker);
      return;
    }
  }
  tracker->recovered_gap = periods != 1u;
  tracker->last_ticks = ticks;
  tracker->last_us = now_us;


  tracker->phase_numerator = phase_add(tracker->phase_numerator, error * (int32_t)tracker->phase_per_tick);
  sample_q16 = error * 65536 / (int32_t)periods;
  if (tracker->consecutive < UMH_CARRIER_SYNC_ACQUIRE_PERIODS) {
    ++tracker->consecutive;
    tracker->drift_ticks_q16 += (sample_q16 - tracker->drift_ticks_q16) / (int32_t)tracker->consecutive;
    if (tracker->consecutive == UMH_CARRIER_SYNC_ACQUIRE_PERIODS)
      tracker->flags = UMH_CARRIER_SYNC_TRACKING;
  } else {
    tracker->drift_ticks_q16 += (sample_q16 - tracker->drift_ticks_q16) / 32;
  }
  tracker->phase_rate_per_us = (int32_t)((int64_t)tracker->drift_ticks_q16 * tracker->phase_per_tick /
                                        (65536u * UMH_CARRIER_SYNC_PERIOD_US));
}

uint8_t carrier_tracker_delay(const umh_carrier_tracker_t *tracker, uint32_t now_us)
{
  uint32_t age = carrier_tracker_age(tracker, now_us);
  uint32_t phase;
  if ((tracker->flags & UMH_CARRIER_SYNC_TRACKING) == 0u || age >= UMH_CARRIER_SYNC_LOSS_US)
    return 0u;
  phase = phase_add(tracker->phase_numerator, tracker->phase_rate_per_us * (int32_t)age);
  return (uint8_t)((phase + PHASE_DEN_PER_STEP / 2u) / PHASE_DEN_PER_STEP);
}

int32_t carrier_tracker_drift_ppb(const umh_carrier_tracker_t *tracker)
{
  return (int32_t)((int64_t)tracker->drift_ticks_q16 * 1000000000 /
                   ((int64_t)65536 * UMH_CARRIER_SYNC_PERIOD_TICKS));
}
