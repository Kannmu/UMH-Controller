#pragma once
#include "device_profile.h"
typedef struct {
  uint32_t generation;
  trims_t trim;
  uint32_t hz; // zero: nominal fallback, no validated sweep yet
} profile_t;
void defaults(profile_t *p);
bool profile_load(profile_t *p);
bool profile_commit(profile_t *p, const trims_t *trim);
