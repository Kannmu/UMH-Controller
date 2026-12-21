#pragma once
#include "engine.h"
#define CAL_Q_COUPLING (1u << 0)
#define CAL_Q_MICS (1u << 1)
#define CAL_Q_FIT (1u << 2)
#define CAL_Q_LEVEL (1u << 4)
#define CAL_Q_GEOM (1u << 5)
#define CAL_Q_VERIFY (1u << 6)
#define CAL_Q_MEASURE (1u << 7)

typedef enum {
  US_CAL_IDLE = 0u,
  US_CAL_WAIT,
  US_CAL_MEASURE,
  US_CAL_SOLVE,
  US_CAL_VERIFY,
  US_CAL_OK,
  US_CAL_FAIL,
  US_CAL_WRITE
} us_cal_state_t;

typedef struct {
  uint8_t phase_byte[CHANNELS], amplitude[CHANNELS];
  uint8_t quality_flags, dead_count, receivers;
  float table_mm, rms_after_deg, verify_gain_db;
} umh_calibration_result_t;
typedef void (*us_cal_progress_cb_t)(uint8_t, uint8_t, void *);
