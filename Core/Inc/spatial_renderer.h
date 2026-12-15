#pragma once
#include "device_profile.h"
typedef struct {
  float x[CHANNELS], y[CHANNELS], z[CHANNELS];
  uint8_t active[CHANNELS], count;
  float scale;
  bool planar;
  uint32_t gain_q16[CHANNELS];
  trims_t trim;
} renderer_t;
void renderer_init(renderer_t *r, const trims_t *t);
bool render(const renderer_t *r, const source_t *points, unsigned count, field_t *out);
