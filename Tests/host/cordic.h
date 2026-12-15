#pragma once
#include <stdint.h>
int umh_cordic_sincos_batch(const float *, float *, float *, uint32_t);
int umh_cordic_phase_batch(const float *, const float *, float *, uint32_t);
void polar_begin(void);
void polar_write(int32_t, int32_t);
uint32_t polar_read(uint8_t *);
