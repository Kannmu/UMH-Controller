#include "engine.h"
#include "fpga_link.h"
#include "system_status.h"
#include <string.h>
#include <stdatomic.h>

static CCM struct {
  envelope_t cfg;
  uint32_t read, write, fraction;
  int32_t ppm;
  uint8_t phase;
  bool armed, started;
} env;
static atomic_uint space = ARENA_BYTES;
bool envelope_room(unsigned n)
{
  return space >= n;
}
void envelope_clear(void)
{
  memset(&env, 0, sizeof env);
  space = ARENA_BYTES;
}
static uint32_t buffered(void)
{
  return env.write - env.read;
}
static int control(uint8_t phase, bool fade_out)
{
  uint8_t args[2] = {phase, ramp_step()};
  env.phase = phase;
  return transact(MOD_CTRL, 1 | (env.cfg.output_hz == 40000 ? 2 : 0) | (fade_out ? 4 : 0), args, 2, NULL)
             ? OK
             : IO_ERROR;
}
int envelope_command(unsigned op, const uint8_t *p, unsigned n, packet_t *reply)
{
  if (op == ENV_BEGIN) {
    envelope_t cfg;
    if (n < sizeof cfg)
      return INVALID;
    memcpy(&cfg, p, sizeof cfg);
    if (cfg.input_hz < 1000 || cfg.input_hz > 192000 ||
        (cfg.output_hz != 20000 && cfg.output_hz != 40000) || cfg.prebuffer < 32 ||
        cfg.prebuffer > ARENA_BYTES / 2)
      return INVALID;
    int rc = decode_field(p + sizeof cfg, n - sizeof cfg, true);
    if (rc)
      return rc;
    // IDLE guarantees a stopped builder and empty FIFO. Do not clear an existing RGB setting here.
    envelope_clear();
    env.cfg = cfg;
    mode = ENVELOPE;
    return fixed_aperture();
  }
  if (mode != ENVELOPE)
    return NOT_READY;
  switch (op) {
  case ENV_PLAY:
    if (n)
      return INVALID;
    env.armed = true;
    break;
  case ENV_FEED: {
    if (!n)
      return INVALID;
    if (n > ARENA_BYTES - buffered())
      return env.armed ? BUSY : NOT_READY;
    unsigned off = env.write % ARENA_BYTES, first = ARENA_BYTES - off;
    if (first > n)
      first = n;
    memcpy(arena.bytes + off, p, first);
    memcpy(arena.bytes, p + first, n - first);
    env.write += n;
    space = ARENA_BYTES - buffered();
    break;
  }
  case ENV_STATUS: {
    if (n)
      return INVALID;
    envelope_status_t s = {buffered(), link_status.fill, env.started, env.ppm};
    memcpy(reply->data, &s, sizeof s);
    reply->h.bytes = sizeof s;
    break;
  }
  default:
    return UNSUPPORTED;
  }
  return OK;
}
int envelope_poll(void)
{
  if (!env.armed || (!env.started && buffered() < env.cfg.prebuffer))
    return OK;
  uint8_t phase;
  if (!carrier_sync_phase(&phase))
    return UNLOCKED;
  if (!transact(SPI_STATUS, 0, NULL, 0, NULL))
    return IO_ERROR;
  if (link_status.flags & UNDERRUN)
    fault(FAULT_UNDERRUN);
  if (link_status.fill < 512) {
    int32_t error = (int32_t)buffered() - env.cfg.prebuffer;
    int32_t goal = error > 500 ? 2000 : error < -500 ? -2000 : 4 * error;
    env.ppm += (goal - env.ppm) / 16;
    uint32_t step =
        (uint32_t)(65536.f * env.cfg.input_hz / env.cfg.output_hz * (1.f + env.ppm * 1e-6f) + 0.5f);
    uint8_t samples[128];
    unsigned count = 0;
    while (count < sizeof samples && buffered() >= 2 && buffered() > (env.fraction + step) / 65536) {
      int a = arena.bytes[env.read % ARENA_BYTES], b = arena.bytes[(env.read + 1) % ARENA_BYTES];
      int value = a + (((b - a) * (int)env.fraction + 32768) >> 16);
      samples[count++] = scalar(value);
      env.fraction += step;
      env.read += env.fraction >> 16;
      env.fraction &= 65535;
      if (env.read >= ARENA_BYTES) {
        env.read -= ARENA_BYTES;
        env.write -= ARENA_BYTES;
      }
    }
    if (count && !transact(MOD_FEED, 0, samples, count, NULL))
      return IO_ERROR;
    if (count) {
      space = ARENA_BYTES - buffered();
      wake_comms();
    }
  }
  if (!env.started || env.phase != phase) {
    env.started = true;
    return control(phase, false);
  }
  return OK;
}
int envelope_fade(void)
{
  if (!env.started)
    return OK;
  if (control(env.phase, true))
    return IO_ERROR;
  uint64_t start = system_time_us();
  do {
    if (!transact(SPI_STATUS, 0, NULL, 0, NULL))
      return IO_ERROR;
    if (!(link_status.flags & MODULATING))
      return OK;
  } while (system_time_us() - start < 2500);
  return IO_ERROR;
}
