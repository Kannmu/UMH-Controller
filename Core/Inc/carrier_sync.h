#ifndef CARRIER_SYNC_H
#define CARRIER_SYNC_H

#include <stdint.h>

typedef enum {
  UMH_CARRIER_SYNC_OFF = 0u,
  UMH_CARRIER_SYNC_FOLLOWER = 1u,
  UMH_CARRIER_SYNC_SOURCE = 2u
} umh_carrier_sync_mode_t;

typedef struct {
  uint8_t mode;
  uint8_t trim;
  uint8_t reserved[2];
} umh_carrier_sync_config_t;

typedef struct {
  uint8_t mode;
  uint8_t flags;
  uint8_t trim;
  uint8_t applied_phase;
  int32_t drift_ppb;
  uint32_t last_edge_age_us;
  uint32_t losses;
} umh_carrier_sync_status_t;

_Static_assert(sizeof(umh_carrier_sync_config_t) == 4u, "carrier config wire size");
_Static_assert(sizeof(umh_carrier_sync_status_t) == 16u, "carrier status wire size");

uint8_t carrier_sync_mode(void);
int carrier_sync_configure(const umh_carrier_sync_config_t *config);
void carrier_sync_get_status(umh_carrier_sync_status_t *status);
/* Returns zero when the follower must not produce motion frames. */
uint8_t carrier_sync_motion_phase(uint8_t *phase);

#endif
