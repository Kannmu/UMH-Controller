#pragma once
#include "device_profile.h"
#include "carrier_sync.h"
#include "system_status.h"
#define V8_MAGIC 0x384Du
#define PAYLOAD 1088u

enum opcode {
  DESCRIBE = 1,
  STATUS,
  ESTOP,
  SYNC_SET,
  SYNC_GET,
  MEDIUM,
  DIRECT = 0x20,
  GUARD,
  RGB,
  STOP,
  SEQ_BEGIN = 0x28,
  SEQ_WRITE,
  SEQ_PLAY,
  SEQ_RATE,
  SEQ_TRANSFORM,
  SEQ_TARGET,
  ENV_BEGIN = 0x30,
  ENV_PLAY,
  ENV_FEED,
  ENV_STATUS,
  MIC_START = 0x40,
  MIC_STOP,
  MIC_READ,
  MIC_DATA,
  MIC_ORIGIN,
  CAL_START = 0x60,
  CAL_STATUS,
  CAL_READ,
  CAL_COMMIT,
  RES_START,
  RES_STATUS
};
enum request_flags { NO_ACK = 1, WAIT_SYNC = 2 };
enum result { OK, INVALID, BUSY, UNLOCKED, IO_ERROR, NOT_READY, UNSUPPORTED };
enum kind { RAW, PHASE, SPACE, PLANE };
enum options { CALIBRATED = 1, LINEARIZE = 2, COLOR = 4, KEEP_PHASE = 8, HOLD_LAST = 16 };
enum mode { IDLE, DIRECT_MODE, SEQUENCE, ENVELOPE, CALIBRATING };
enum { STEP, LINEAR, SPLINE };
enum { CONTINUOUS = 1, BASEBAND = 2 };
enum {
  FAULT_SPI = 1,
  FAULT_SYNC = 2,
  FAULT_NV = 4,
  FAULT_CAL = 8,
  FAULT_TIMING = 16,
  FAULT_OVERFLOW = 32,
  FAULT_UNDERRUN = 64,
  FAULT_OLED = 128
};
typedef struct {
  uint16_t magic;
  uint8_t op, result;
  uint32_t seq;
  uint16_t bytes, flags;
} header_t;
typedef struct {
  header_t h;
  uint8_t data[PAYLOAD];
} packet_t;
typedef struct {
  uint8_t kind, options, gain, count;
  rgb_t rgb;
  uint8_t reserved;
} direct_t;
typedef struct {
  uint8_t kind, options, interpolation, kernel;
  uint16_t count, hz;
  uint32_t loops, step_us, max_speed, max_accel;
} sequence_t;
typedef struct {
  uint32_t scale_q16, ease_ms;
} rate_t;
typedef struct {
  position_t offset;
  int32_t mdeg[3];
} transform_t;
typedef struct {
  uint32_t input_hz;
  uint16_t output_hz, prebuffer;
} envelope_t;
typedef struct {
  uint32_t buffered;
  uint16_t fifo, started;
  int32_t servo_ppm;
} envelope_status_t;
typedef struct {
  uint16_t start, step;
  uint8_t width, count, flags, reserved;
} sense_t;
typedef struct {
  uint32_t first, origin_us;
  uint8_t count, flags, width, overflow;
} stream_t;
typedef struct {
  uint32_t now_us, faults, generation, missed;
  uint16_t fifo, load_permille;
  uint8_t mode, link, ready, sense, role, locked, cal_state, progress;
} status_t;
typedef struct {
  umh_sync_status_t edge;
  umh_carrier_sync_status_t carrier;
} sync_t;
typedef struct {
  uint8_t state, progress, quality, dead;
  float distance_mm, rms_deg, gain_db;
  uint8_t amplitude[CHANNELS], bad[11], receivers; /* bit 7: evaluated; bits 0..3: qualified RX */
} cal_status_t;
typedef struct {
  uint8_t state, progress, quality, receivers;
  uint32_t saved_hz, test_hz, best_hz;
  float score, peak, nominal, distance_mm;
} resonance_t;
WIRE_SIZE(resonance_t, 32);
WIRE_SIZE(header_t, 12);
WIRE_SIZE(direct_t, 8);
WIRE_SIZE(sequence_t, 24);
WIRE_SIZE(transform_t, 24);
WIRE_SIZE(rate_t, 8);
WIRE_SIZE(envelope_t, 8);
WIRE_SIZE(envelope_status_t, 12);
WIRE_SIZE(sense_t, 8);
WIRE_SIZE(stream_t, 12);
WIRE_SIZE(status_t, 28);
WIRE_SIZE(sync_t, 32);
WIRE_SIZE(cal_status_t, 112);
_Static_assert(offsetof(packet_t, data) == 12 && PAYLOAD >= sizeof(umh_device_profile_t),
               "CDC payload");
unsigned v8_parse(packet_t *packet, unsigned *used, const uint8_t *data, unsigned bytes,
                  bool *ready);
