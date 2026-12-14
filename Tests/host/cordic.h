#pragma once
#include <stdint.h>
int umh_cordic_sincos_batch(const float *, float *, float *, uint32_t);
int umh_cordic_phase_batch(const float *, const float *, float *, uint32_t);
int umh_cordic_phase8_batch(const float *, const float *, uint8_t *, uint32_t);
