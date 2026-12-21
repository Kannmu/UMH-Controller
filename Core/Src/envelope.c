#include "engine.h"
#include "fpga_link.h"
#include <string.h>
#include <stdatomic.h>

_Static_assert(ARENA_BYTES == 65536u, "envelope ring mask");
static CCM struct {
  envelope_t cfg;
  uint32_t read, write, fraction;
  int32_t ppm_q16;
  uint8_t phase, divider;
  bool armed, started;
} env;
static atomic_uint space = ARENA_BYTES;
bool envelope_room(unsigned n) { return space >= n; }
void envelope_clear(void)
{
  memset(&env, 0, sizeof env);
  space = ARENA_BYTES;
}
static uint32_t buffered(void) { return env.write - env.read; }
static int control(uint8_t phase, bool wait_edge)
{
  uint8_t args[1] = {phase};
  env.phase = phase;
  return transact(MOD_CTRL, 1 | (env.divider == 1 ? 2 : 0) | (wait_edge ? 4 : 0), args, 1)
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
        (cfg.output_hz != 20000 && cfg.output_hz != NOMINAL_HZ &&
         cfg.output_hz != carrier_hz && cfg.output_hz != carrier_hz / 2) || cfg.prebuffer < 32 ||
        cfg.prebuffer > ARENA_BYTES / 2)
      return INVALID;
    int rc = decode_field(p + sizeof cfg, n - sizeof cfg, true);
    if (rc)
      return rc;
    // IDLE guarantees a stopped builder and empty FIFO. Do not clear an existing RGB setting here.
    envelope_clear();
    // 20/40 kHz remain valid half/full selectors for v8 hosts.
    env.divider = cfg.output_hz == NOMINAL_HZ || cfg.output_hz == carrier_hz ? 1 : 2;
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
    if (env.armed)
      return BUSY;
    env.armed = true;
    break;
  case ENV_FEED: {
    if (!n)
      return INVALID;
    if (n > ARENA_BYTES - buffered())
      return env.armed ? BUSY : NOT_READY;
    unsigned off = env.write & 0xFFFFu, first = ARENA_BYTES - off;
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
    envelope_status_t s = {buffered(), link_status.fill, env.started, env.ppm_q16 / 65536};
    memcpy(reply->data, &s, sizeof s);
    reply->h.bytes = sizeof s;
    break;
  }
  default:
    return UNSUPPORTED;
  }
  return OK;
}
static int service(uint32_t previous, bool wait_edge)
{
  if (!env.armed || (!env.started && buffered() < env.cfg.prebuffer))
    return OK;
  uint8_t phase;
  if (!carrier_sync_phase(&phase))
    return UNLOCKED;
  if (previous == link_status.epoch && !transact(SPI_STATUS, 0, NULL, 0))
    return IO_ERROR;
  if (link_status.flags & UNDERRUN)
    fault(FAULT_UNDERRUN);
  if (link_status.fill < 512) {
    // Convert hardware occupancy to input samples before comparing it
    // with the host watermark. Filtering in Q16 retains sub-ppm motion.
    // Keep an exact 1:2 ratio even for odd integer carrier frequencies.
    uint32_t input = env.cfg.input_hz * env.divider;
    int32_t queued = ((uint32_t)link_status.fill * input + carrier_hz / 2) / carrier_hz;
    int32_t error = (int32_t)buffered() + queued - env.cfg.prebuffer;
    int32_t goal = error > 500 ? 2000 : error < -500 ? -2000 : 4 * error;
    env.ppm_q16 += (goal * 65536 - env.ppm_q16) / 16;
    uint32_t step = (uint32_t)(65536.f * input / carrier_hz *
                                   (1.f + env.ppm_q16 * (1e-6f / 65536.f)) +
                               0.5f);
    uint8_t samples[128];
    unsigned count = 0;
    while (count < sizeof samples && buffered() >= 2 &&
           buffered() > (env.fraction + step) / 65536) {
      int a = arena.bytes[env.read & 0xFFFFu], b = arena.bytes[(env.read + 1) & 0xFFFFu];
      int value = a + (((b - a) * (int)env.fraction + 32768) >> 16);
      samples[count++] = scalar(value);
      env.fraction += step;
      env.read += env.fraction >> 16;
      env.fraction &= 65535;
    }
    if (count && !transact(MOD_FEED, 0, samples, count))
      return IO_ERROR;
    if (count) {
      space = ARENA_BYTES - buffered();
      wake_comms();
    }
  }
  if (!env.started || env.phase != phase) {
    env.started = true;
    return control(phase, wait_edge);
  }
  return OK;
}
int envelope_poll(uint32_t previous) { return service(previous, false); }
int envelope_arm(void)
{
  if (env.armed)
    return BUSY;
  if (buffered() < env.cfg.prebuffer)
    return NOT_READY;
  env.armed = true;
  return service(link_status.epoch, true);
}
