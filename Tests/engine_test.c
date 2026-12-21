#include "engine.h"
#include "fpga_link.h"
#include "carrier_sync_tracker.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

arena_t arena;
uint8_t mode;
uint32_t carrier_hz = NOMINAL_HZ;
static field_t last;
static int writes, kind, phase = 5, locked = 1;
static source_t source;
static unsigned rendered;
bool credit(void) { return true; }
uint8_t carrier_sync_mode(void) { return UMH_CARRIER_SYNC_FOLLOWER; }
uint8_t carrier_sync_phase(uint8_t *bias)
{
  *bias = phase;
  return locked;
}
static unsigned missed;
void missed_frames(uint32_t n) { missed += n; }
link_status_t link_status;
static unsigned fed, wakes;
static uint8_t samples[128];
void fault(uint32_t f)
{
  (void)f;
  assert(0);
}
uint64_t system_time_us(void) { return 0; }
void wake_comms(void) { wakes++; }
bool render(const renderer_t *r, const source_t *p, unsigned n, field_t *out)
{
  (void)r;
  rendered = n;
  source = p[0];
  memset(out, 0, sizeof *out);
  out->ch[0].level = p->amp;
  return true;
}
bool transact(uint8_t op, uint8_t flags, const void *src, unsigned n)
{
  if (op == SET_RAMP)
    assert(flags == 16 || flags == 4);
  kind = op;
  writes++;
  if (op == MOD_FEED) {
    assert(n <= sizeof samples);
    memcpy(samples, src, n);
    fed += n;
  }
  if (op == MOD_CTRL) {
    assert(n == 1);
    assert(*(const uint8_t *)src == phase);
  }

  if (op == TX_FULL) {
    assert(n >= sizeof last);
    memcpy(&last, src, sizeof last);
  }
  if (op == TX_PHASE) {
    assert(n == CHANNELS);
    for (unsigned i = 0; i < n; i++)
      last.ch[i].phase = ((const uint8_t *)src)[i];
  }
  return true;
}
static void test_emitter(void)
{
  emitter_init();
  field_t f = {0};
  f.ch[0] = (channel_t){253, 255};
  apply_raw(&f, false);
  assert(!emit(false));
  assert(last.ch[0].phase == 2 && last.ch[0].level == 128 && writes == 1);
  assert(!emit(false) && !emitter_poll() && writes == 1);
  emitter_gate(true);
  assert(!emit(false) && writes == 2 && kind == TX_PHASE);
  phase = 6;
  assert(!emitter_poll() && last.ch[0].phase == 3 && kind == TX_PHASE);
  locked = 0;
  assert(emit(false) == UNLOCKED && writes == 3);
  locked = 1;
  assert(!guard(32, 255, 0) && !last.ch[0].level);
  mode = CALIBRATING;
  assert(program_guard(true) && kind == SET_RAMP);
  assert(!emit(true) && last.ch[0].level == 16);
  mode = IDLE;
  assert(!guard(8, 255, 255));
  assert(!fade() && kind == TX_STOP);
  output_options(255, true);
  assert(scalar(64) == 43 && scalar(255) == 128);
  renderer.trim.ch[0] = (trim_t){3, 255, 0};
  apply_raw(&f, true);
  assert(!target.field.ch[0].level);
  puts("PASS duty, soft start/stop, calibration, sync, hold and forced gate");
}
static void upload(sequence_t cfg, const void *frames, unsigned bytes)
{
  uint8_t data[1024];
  memcpy(data, &cfg, sizeof cfg);
  source_t kernel[2] = {{{10, 0, 0}, 255, 0, 0}, {{-10, 0, 0}, 255, 128, 0}};
  memcpy(data + sizeof cfg, kernel, cfg.kernel * sizeof(source_t));
  assert(!sequence_command(SEQ_BEGIN, data, sizeof cfg + cfg.kernel * sizeof(source_t)));
  assert(sequence_command(SEQ_PLAY, NULL, 0) == NOT_READY);
  uint32_t off = 1;
  memcpy(data, &off, 4);
  memcpy(data + 4, frames, bytes);
  assert(sequence_command(SEQ_WRITE, data, bytes + 4) == INVALID);
  off = 0;
  memcpy(data, &off, 4);
  assert(!sequence_command(SEQ_WRITE, data, bytes + 4));
  assert(!sequence_command(SEQ_PLAY, NULL, 0));
}
static void test_sequence(void)
{
  emitter_reset();
  sequence_clear();
  sequence_t cfg = {RAW, 0, LINEAR, 0, 2, 1000, 0, 2000, 0, 0};
  field_t a[2] = {0};
  a[0].ch[0] = (channel_t){250, 20};
  a[1].ch[0] = (channel_t){6, 60};
  upload(cfg, a, sizeof a);
  assert(sequence_tick(100) == 1000);
  sequence_tick(1100);
  assert(target.field.ch[0].level == 40 && target.field.ch[0].phase == 0);
  cfg.options = KEEP_PHASE;
  a[0].ch[0].phase = 10;
  a[1].ch[0].phase = 20;
  upload(cfg, a, sizeof a);
  sequence_tick(1500);
  assert(target.field.ch[0].phase == 15);
  cfg.kind = SPACE;
  cfg.options = COLOR;
  cfg.kernel = 2;
  cfg.interpolation = SPLINE;
  node_t nodes[2] = {{{10, 0, 50}, 60, {1, 2, 3}}, {{30, 0, 50}, 80, {3, 4, 5}}};
  upload(cfg, nodes, sizeof nodes);
  transform_t t = {{5, 0, 0}, {0, 0, 90000}};
  assert(!sequence_command(SEQ_TRANSFORM, (const uint8_t *)&t, sizeof t));
  sequence_tick(2000);
  sequence_tick(3000);
  assert(rendered == 2 && source.amp == 70 && target.rgb.g == 3 && source.p.y_um == 30);
  sequence_t huge = {RAW, 0, STEP, 0, 65535, 100, 0, 10000, 0, 0};
  assert(sequence_command(SEQ_BEGIN, (void *)&huge, sizeof huge) == BUSY);
  puts("PASS Arena bounds, shortest arc, KEEP_PHASE, spline, rigid kernel and RGB");
}
static void test_clock(void)
{
  emitter_reset();
  sequence_clear();
  sequence_t c = {PHASE, 0, LINEAR, 0, 2, 3000, 0, 2000, 0, 0};
  uint8_t frames[2][CHANNELS] = {{0}};
  frames[0][0] = 2;
  frames[1][0] = 130;
  upload(c, frames, sizeof frames);
  uint32_t start = UINT32_MAX - 1234, now = start;
  for (unsigned i = 0; i < c.hz; i++) {
    uint32_t wait = sequence_tick(now);
    assert(now - start == i * 1000000u / c.hz);
    if (i == 3)
      assert(target.field.ch[0].phase == (uint8_t)(2 - 64));
    now += wait;
  }
  assert(now - start == 1000000u && !missed);
  assert(sequence_tick(now + 999) == 1 && missed == 2);
  assert(sequence_tick(now + 2000) == 333 && missed == 5);
  sequence_clear();
  c.options = HOLD_LAST;
  c.loops = 1;
  c.hz = 1000;
  c.step_us = 2000;
  upload(c, frames, sizeof frames);
  assert(sequence_tick(0) == 1000);
  assert(sequence_tick(1000) == 1000);
  assert(sequence_tick(2000) == 1000 && target.field.ch[0].phase == 130);
  assert(sequence_tick(3000) == UINT32_MAX);
  sequence_clear();
  c.count = 1;
  upload(c, frames, CHANNELS);
  assert(sequence_tick(0) == 1000 && sequence_tick(2000) == 1000 &&
         sequence_tick(3000) == UINT32_MAX);
  assert(target.field.ch[0].phase == 2);
  puts("PASS HOLD_LAST duration and singleton");
  puts("PASS fractional scheduling, wrap, negative half-turn and exact missed count");
}
static void test_envelope(void)
{
  struct {
    envelope_t e;
    direct_t d;
  } config = {{20000, 40000, 32}, {.kind = PLANE, .gain = 255}};
  uint8_t data[1024];
  for (unsigned i = 0; i < sizeof data; i++)
    data[i] = i % 129;
  emitter_reset();
  envelope_clear();
  mode = IDLE;
  renderer.trim.ch[0] = (trim_t){0, 255, 1};
  assert(!envelope_command(ENV_BEGIN, (const uint8_t *)&config, sizeof config, NULL));
  assert(mode == ENVELOPE && last.ch[0].level == 1);
  assert(!envelope_command(ENV_PLAY, NULL, 0, NULL));
  assert(!envelope_command(ENV_FEED, data, 31, NULL));
  assert(!envelope_poll(link_status.epoch) && !fed);
  assert(!envelope_command(ENV_FEED, data + 31, 1, NULL));
  assert(!envelope_poll(link_status.epoch) && fed == 62 && samples[0] == 0 && samples[1] == 1 &&
         samples[2] == 1 && samples[61] == 31);
  assert(kind == MOD_CTRL && wakes == 1);
  // At 20 -> 40 kHz the 62 staged samples exactly replace 31 input samples.
  link_status.fill = 62;
  int prior = writes;
  assert(!envelope_poll(link_status.epoch - 1) && writes == prior);
  packet_t reply;
  envelope_status_t status;
  assert(!envelope_command(ENV_STATUS, NULL, 0, &reply));
  memcpy(&status, reply.data, sizeof status);
  assert(status.buffered == 1 && status.servo_ppm == 0);
  link_status.fill = 64;
  for (unsigned i = 0; i < 8; i++)
    assert(!envelope_poll(link_status.epoch - 1));
  assert(!envelope_command(ENV_STATUS, NULL, 0, &reply));
  memcpy(&status, reply.data, sizeof status);
  assert(status.servo_ppm > 0);

  for (unsigned i = 0; i < ARENA_BYTES / 1024 - 1; i++)
    assert(!envelope_command(ENV_FEED, data, 1024, NULL));
  assert(!envelope_command(ENV_FEED, data, 1023, NULL));
  assert(!envelope_room(1) && envelope_command(ENV_FEED, data, 1, NULL) == BUSY);
  link_status.fill = 512;
  assert(!envelope_poll(link_status.epoch) && !envelope_room(1));
  link_status.fill = 0;
  assert(!envelope_poll(link_status.epoch) && envelope_room(64));
  assert(!envelope_command(ENV_FEED, data, 64, NULL));
  assert(!envelope_command(ENV_STATUS, NULL, 0, &reply));
  memcpy(&status, reply.data, sizeof status);
  assert(status.buffered == ARENA_BYTES && status.servo_ppm > 0 && status.started);
  locked = 0;
  assert(envelope_poll(link_status.epoch) == UNLOCKED);
  locked = 1;
  assert(!fade());
  envelope_clear();
  assert(envelope_room(ARENA_BYTES));
  puts("PASS envelope prebuffer, interpolation, servo, ring wrap, backpressure and recovery");
}
static void test_sync(void)
{
  umh_carrier_tracker_t tracker = {0};
  carrier_tracker_arm(&tracker);
  for (unsigned i = 0; i <= 32; i++)
    carrier_tracker_edge(&tracker, i * 42500, i * 1000);
  assert(tracker.flags & UMH_CARRIER_SYNC_TRACKING);
  carrier_tracker_poll(&tracker, 36500);
  assert(tracker.flags == UMH_CARRIER_SYNC_LOSS_LATCHED);
  assert(tracker.losses == 1);
  carrier_hz = 38000;
  carrier_tracker_arm(&tracker);
  for (unsigned i = 0; i <= 32; i++)
    carrier_tracker_edge(&tracker, i * 42510, i * 1000);
  assert(carrier_tracker_delay(&tracker, 32000) == 73);
  carrier_hz = NOMINAL_HZ;
  puts("PASS follower lock, calibrated phase scale, counter wrap and loss");
}
int main(void)
{
  test_emitter();
  test_sequence();
  test_clock();
  test_envelope();
  test_sync();
  return 0;
}
