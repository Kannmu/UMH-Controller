#pragma once
#include "umh_protocol.h"
#include "spatial_renderer.h"
#include "eeprom_profile.h"

typedef struct {
  float re[4][CHANNELS], im[4][CHANNELS];
  union {
    float profile[64 * 8];
    struct {
      float d_re[4][CHANNELS], d_im[4][CHANNELS];
    } rotated;
  } scratch;
  float a_re[CHANNELS], a_im[CHANNELS], sort[CHANNELS], gates[16 * 8];
  renderer_t renderer;
  struct {
    uint8_t header[12];
    int16_t iq[512];
  } capture;
} solver_t;
typedef union {
  uint8_t bytes[ARENA_BYTES];
  solver_t solver;
} arena_t;
WIRE_SIZE(arena_t, ARENA_BYTES);
extern arena_t arena;

typedef struct {
  field_t field;
  rgb_t rgb;
} target_t;
extern renderer_t renderer;
extern target_t target;
extern uint8_t mode;
int decode_field(const uint8_t *data, unsigned bytes, bool fixed);
int emit(bool force);
int emit_rgb(rgb_t color);
void emitter_init(void);
int guard(unsigned steps, unsigned brightness);
int emitter_poll(void);
int fade(void);
void emitter_reset(void);
int fixed_aperture(void);
uint8_t scalar(uint8_t value);
int sequence_command(unsigned op, const uint8_t *p, unsigned n);
uint32_t sequence_tick(uint32_t now);
void sequence_clear(void);
int envelope_command(unsigned op, const uint8_t *p, unsigned n, packet_t *reply);
int envelope_poll(void);
int envelope_fade(void);
void envelope_clear(void);

void emergency(void);
void fault(uint32_t bits);
void status_snapshot(status_t *s);
void publish_load(unsigned load);
void request_calibration(void);
void ui_task(void *unused);
void comms_task(void *unused);
int route(const packet_t *req, packet_t *reply);
void wake_comms(void);
void wake_comms_isr(void);
packet_t *stream_reserve(void);
void stream_publish(packet_t *p);
void stream_reset(void);
void us_calibration_run(profile_t *p, cal_status_t *status);
int measure(const field_t *f, const sense_t *s, uint32_t burst_us);
unsigned ramp_step(void);
void output_options(unsigned gain, bool linear);
void apply_raw(const field_t *raw, bool calibrated);
void missed_frames(uint32_t n);

bool cancelled(void);

void emitter_gate(bool enabled);
bool envelope_room(unsigned n);
