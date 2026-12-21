#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#define ARENA_BYTES (64u * 1024u)
#define NOMINAL_HZ 40000u
#define MIN_HZ 36000u
#define MAX_HZ 44000u
extern uint32_t carrier_hz;
#define CHANNELS 84u
#define SOURCES 8u
#define CCM __attribute__((section(".ccmram"), aligned(8)))
#define WIRE_SIZE(t, n) _Static_assert(sizeof(t) == (n), #t " wire size")

typedef struct {
  uint8_t r, g, b;
} rgb_t;
typedef struct {
  uint8_t phase, level;
} channel_t;
typedef struct {
  channel_t ch[CHANNELS];
} field_t;
typedef struct {
  int32_t x_um, y_um, z_um;
} position_t;
typedef struct {
  position_t p;
  uint8_t amp, phase;
  uint16_t reserved;
} source_t;
typedef struct {
  position_t p;
  uint8_t amp;
  rgb_t rgb;
} node_t;
typedef struct {
  char model[8];
  uint16_t version, channels;
  uint32_t carrier_hz, timebase_hz, sound_speed_um_per_s, arena_bytes, generation;
  position_t coordinates[CHANNELS];
} umh_device_profile_t;
extern const umh_device_profile_t device;
extern uint32_t sound_speed_um_per_s;

typedef struct {
  uint8_t phase, gain, enabled;
} trim_t;
typedef struct {
  trim_t ch[CHANNELS];
  rgb_t rgb_gain;
  uint8_t reserved;
} trims_t;
WIRE_SIZE(trims_t, 256);
WIRE_SIZE(umh_device_profile_t, 1040);
WIRE_SIZE(field_t, 168);
WIRE_SIZE(source_t, 16);
WIRE_SIZE(node_t, 16);
