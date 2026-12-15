#include "engine.h"
#include "fpga_link.h"
#include "carrier_sync_tracker.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

arena_t arena;
uint8_t mode;
static field_t last;
static int writes, kind, phase = 5, locked = 1;
static source_t source;
static unsigned rendered;
bool credit(void)
{
  return true;
}
uint8_t carrier_sync_mode(void)
{
  return UMH_CARRIER_SYNC_FOLLOWER;
}
uint8_t carrier_sync_phase(uint8_t *bias)
{
  *bias = phase;
  return locked;
}
static unsigned missed;
void missed_frames(uint32_t n)
{
  missed += n;
}
link_status_t link_status;
static unsigned fed, wakes;
static uint8_t samples[128];
void fault(uint32_t f)
{
  (void)f;
  assert(0);
}
uint64_t system_time_us(void)
{
  return 0;
}
void wake_comms(void)
{
  wakes++;
}
bool render(const renderer_t *r, const source_t *p, unsigned n, field_t *out)
{
  (void)r;
  rendered = n;
  source = p[0];
  memset(out, 0, sizeof *out);
  out->ch[0].level = p->amp;
  return true;
}
bool transact(uint8_t op, uint8_t flags, const void *src, unsigned n, uint8_t *dst)
{
  (void)flags;
  (void)dst;
  kind = op;
  writes++;
  if (op == MOD_FEED) {
    assert(n <= sizeof samples);
    memcpy(samples, src, n);
    fed += n;
  }
  if (op == MOD_CTRL) {
    assert(n == 2);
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
  for (unsigned i = 1; i <= 8; i++) {
    assert(!emit(false));
    assert(last.ch[0].phase == 2 && last.ch[0].level == i * 16);
  }
  assert(writes == 8);
  assert(!emit(false) && writes == 8);
  emitter_gate(true);
  assert(!emit(false) && writes == 9 && kind == TX_PHASE);
  phase = 6;
  assert(!emitter_poll() && last.ch[0].phase == 3 && kind == TX_PHASE);
  locked = 0;
  assert(emit(false) == UNLOCKED && writes == 10);
  locked = 1;
  assert(!fade() && !last.ch[0].level);
  assert(!emit(false) && last.ch[0].level == 16);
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
  assert(!envelope_poll() && !fed);
  assert(!envelope_command(ENV_FEED, data + 31, 1, NULL));
  assert(!envelope_poll() && fed == 62 && samples[0] == 0 && samples[1] == 1 && samples[2] == 1 &&
         samples[61] == 31);
  assert(kind == MOD_CTRL && wakes == 1);
  for (unsigned i = 0; i < ARENA_BYTES / 1024 - 1; i++)
    assert(!envelope_command(ENV_FEED, data, 1024, NULL));
  assert(!envelope_command(ENV_FEED, data, 1023, NULL));
  assert(!envelope_room(1) && envelope_command(ENV_FEED, data, 1, NULL) == BUSY);
  link_status.fill = 512;
  assert(!envelope_poll() && !envelope_room(1));
  link_status.fill = 0;
  assert(!envelope_poll() && envelope_room(64));
  assert(!envelope_command(ENV_FEED, data, 64, NULL));
  packet_t reply;
  envelope_status_t status;
  assert(!envelope_command(ENV_STATUS, NULL, 0, &reply));
  memcpy(&status, reply.data, sizeof status);
  assert(status.buffered == ARENA_BYTES && status.servo_ppm > 0 && status.started);
  locked = 0;
  assert(envelope_poll() == UNLOCKED);
  locked = 1;
  assert(!envelope_fade());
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
  puts("PASS follower lock, counter wrap and loss");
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
