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
uint8_t master_gain(void);
int guard(unsigned steps, unsigned brightness, unsigned master);
bool program_guard(bool probe);
int steer(const uint8_t *data, unsigned n);
int prepare_field(void);
int sequence_arm(void);
void sequence_release(uint32_t now);
int envelope_arm(void);
int emitter_poll(void);
int fade(void);
void emitter_reset(void);
int fixed_aperture(void);
uint8_t scalar(uint8_t value);
int sequence_command(unsigned op, const uint8_t *p, unsigned n);
uint32_t sequence_tick(uint32_t now);
bool sequence_active(void);
bool sequence_due(uint32_t now);
void sequence_clear(void);
int envelope_command(unsigned op, const uint8_t *p, unsigned n, packet_t *reply);
int envelope_poll(uint32_t previous);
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
// A burst of 12 + 320 bytes at 42.5 MHz occupies 62.5 us on the wire.
// The DMA target follows the USB header and stream metadata.
typedef struct {
  header_t h;
  stream_t info;
  uint8_t samples[320];
} stream_packet_t;
WIRE_SIZE(stream_packet_t, 344);
stream_packet_t *stream_reserve(void);
void stream_publish(void);
void stream_reset(void);
void us_calibration_run(profile_t *p, cal_status_t *status);
bool resonance_run(profile_t *p, resonance_t *s, bool dry_run);
int measure(const field_t *f, const sense_t *s, uint32_t burst_us, uint32_t hz);
void output_options(unsigned gain, bool linear);
void calibrate_field(void);
void apply_raw(const field_t *raw, bool calibrated);
void missed_frames(uint32_t n);

bool cancelled(void);

void emitter_gate(bool enabled);
bool envelope_room(unsigned n);
