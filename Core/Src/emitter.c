#include "engine.h"
#include "fpga_link.h"
#include <string.h>

CCM renderer_t renderer;
CCM target_t target;
static CCM struct {
  target_t physical;
  field_t raw;
  uint8_t levels[256];
  uint8_t steps, brightness, local, gain, master;
  bool linear, valid, gate;
} output;

static __attribute__((section(".ccm_ro"))) const uint8_t duty[129] = {
    0,  1,  1,  2,  3,  3,  4,  4,  5,  6,  6,  7,   8,   8,   9,   10,  10,  11,  11, 12, 13, 13,
    14, 15, 15, 16, 17, 17, 18, 19, 19, 20, 21, 21,  22,  23,  23,  24,  25,  25,  26, 27, 27, 28,
    29, 29, 30, 31, 31, 32, 33, 33, 34, 35, 35, 36,  37,  38,  38,  39,  40,  40,  41, 42, 43, 43,
    44, 45, 46, 46, 47, 48, 49, 49, 50, 51, 52, 53,  53,  54,  55,  56,  57,  57,  58, 59, 60, 61,
    62, 63, 64, 64, 65, 66, 67, 68, 69, 70, 71, 72,  73,  74,  75,  76,  77,  78,  80, 81, 82, 83,
    84, 86, 87, 88, 90, 91, 92, 94, 96, 97, 99, 101, 103, 105, 108, 110, 114, 118, 128};
static uint8_t scale(unsigned v, unsigned gain) { return (v * gain + 127) / 255; }
uint8_t scalar(uint8_t value) { return output.levels[value]; }
static unsigned ramp_step(void) { return (128u + output.steps - 1) / output.steps; }
void emitter_reset(void)
{
  target = (target_t){0};
  output.valid = false;
  output.physical.rgb = (rgb_t){0};
  output_options(255, false);
  memset(&output.raw, 0, sizeof output.raw);
}
void emitter_gate(bool enabled) { output.gate = enabled; }
void emitter_init(void)
{
  memset(&output, 0, sizeof output);
  output.steps = 8;
  output.master = 255;
  output.brightness = 255;
  emitter_reset();
}
void output_options(unsigned gain, bool linear)
{
  output.local = gain;
  gain = scale(gain, output.master);
  if (gain == output.gain && linear == output.linear)
    return;
  output.gain = gain;
  output.linear = linear;
  for (unsigned i = 0; i <= 128; ++i) {
    unsigned v = scale(i, gain);
    output.levels[i] = linear ? duty[v] : v;
  }
  memset(output.levels + 129, output.levels[128], 127);
}
void calibrate_field(void)
{
  for (unsigned i = 0; i < CHANNELS; i++) {
    trim_t t = renderer.trim.ch[i];
    channel_t *c = &target.field.ch[i];
    c->phase += t.phase;
    c->level = t.enabled ? scale(c->level, t.gain) : 0;
  }
}
void apply_raw(const field_t *raw, bool calibrated)
{
  output.raw = *raw;
  target.field = *raw;
  if (calibrated)
    calibrate_field();
}
int decode_field(const uint8_t *p, unsigned n, bool fixed)
{
  direct_t d;
  if (n < sizeof d)
    return INVALID;
  memcpy(&d, p, sizeof d);
  p += sizeof d;
  n -= sizeof d;
  if (d.reserved || (d.options & ~7u))
    return INVALID;
  field_t raw = {0};
  if (d.kind == SPACE) {
    if (!d.count || d.count > SOURCES || n != sizeof(source_t) * d.count)
      return INVALID;
    source_t pts[SOURCES];
    memcpy(pts, p, n);
    for (unsigned i = 0; i < d.count; i++)
      if (pts[i].reserved)
        return INVALID;
    if (!render(&renderer, pts, d.count, &target.field))
      return IO_ERROR;
    output.raw = target.field;
  } else {
    if (d.count)
      return INVALID;
    if (d.kind == RAW && n == sizeof raw)
      memcpy(&raw, p, n);
    else if (d.kind == PHASE && n == CHANNELS) {
      raw = output.raw;
      for (unsigned i = 0; i < CHANNELS; i++)
        raw.ch[i].phase = p[i];
    } else if (d.kind == PLANE && fixed && !n) {
      for (unsigned i = 0; i < CHANNELS; i++)
        raw.ch[i].level = 128;
      d.options |= CALIBRATED;
    } else
      return INVALID;
    apply_raw(&raw, d.options & CALIBRATED);
  }
  output_options(d.gain, d.options & LINEARIZE);
  if (d.options & COLOR)
    target.rgb = d.rgb;
  return OK;
}

static rgb_t grb(void)
{
  rgb_t g = renderer.trim.rgb_gain;
  return (rgb_t){scale(scale(target.rgb.g, g.g), output.brightness),
                 scale(scale(target.rgb.r, g.r), output.brightness),
                 scale(scale(target.rgb.b, g.b), output.brightness)};
}
int emit_rgb(rgb_t color)
{
  target.rgb = color;
  rgb_t v = grb();
  if (!memcmp(&v, &output.physical.rgb, 3))
    return OK;
  if (!transact(TX_RGB, 0, &v, 3))
    return IO_ERROR;
  output.physical.rgb = v;
  return OK;
}
bool program_guard(bool probe) { return transact(SET_RAMP, probe ? 16 : ramp_step(), NULL, 0); }
uint8_t master_gain(void) { return output.master; }
int guard(unsigned steps, unsigned brightness, unsigned master)
{
  if (steps < 2 || steps > 32 || master > 255 || brightness > 255)
    return INVALID;
  output.steps = steps;
  output.brightness = brightness;
  if (!program_guard(false))
    return IO_ERROR;
  bool change = output.master != master;
  output.master = master;
  output_options(output.local, output.linear);
  if (change && output.valid && mode != ENVELOPE && !output.gate)
    return emit(false);
  return emit_rgb(target.rgb);
}

// The SPI payload always carries acoustic centres. The final hardware stage
// subtracts half the actual width, including every interpolated FIFO sample.
static inline int submit(bool force, bool fixed, bool armed)
{
  uint8_t bias = 0, phases[CHANNELS];
  if (!carrier_sync_phase(&bias))
    return UNLOCKED;
  rgb_t rgb = grb();
  bool color = memcmp(&output.physical.rgb, &rgb, sizeof rgb) != 0;
  unsigned widths = !output.valid || fixed, changed = force;

  // The sole owner can pack into its cache in place. No cache entry is
  // reusable after a failed commit, even if only phases changed.
  if (fixed)
    bias = 0; // MOD_CTRL applies the common bias for fixed apertures.
  for (unsigned i = 0; i < CHANNELS; i++) {
    channel_t c = target.field.ch[i];
    c.level = fixed                 ? c.level != 0
              : mode == CALIBRATING ? (c.level > 16 ? 16 : c.level)
                                    : scalar(c.level);
    if (c.level)
      c.phase += bias;
    phases[i] = c.phase;
    channel_t *last = &output.physical.field.ch[i];
    widths |= last->level ^ c.level;
    changed |= last->phase ^ c.phase;
    *last = c;
  }
  if (!widths && !changed)
    return color ? emit_rgb(target.rgb) : OK;
  output.valid = false;
  if (!credit())
    return IO_ERROR;
  output.physical.rgb = rgb;
  bool ok = !widths && !color
                ? transact(TX_PHASE, 0, phases, sizeof phases)
                : transact(TX_FULL, (armed ? 4 : 0) | (fixed ? 2 : 0) | color, &output.physical,
                           sizeof(field_t) + (color ? sizeof rgb : 0));
  output.valid = ok;
  return ok ? OK : IO_ERROR;
}
int fixed_aperture(void) { return submit(true, true, false); }
int steer(const uint8_t *p, unsigned n)
{
  if (n < sizeof(direct_t))
    return INVALID;
  direct_t d;
  memcpy(&d, p, sizeof d);
  p += sizeof d;
  n -= sizeof d;
  if (d.reserved || (d.options & ~CALIBRATED) || d.gain != 255)
    return INVALID;
  uint8_t phase[CHANNELS];
  if (d.kind == PHASE && !d.count && n == CHANNELS) {
    for (unsigned i = 0; i < CHANNELS; i++)
      phase[i] = p[i] + ((d.options & CALIBRATED) ? renderer.trim.ch[i].phase : 0);
  } else if (d.kind == SPACE && d.count && d.count <= SOURCES && n == d.count * sizeof(source_t)) {
    source_t src[SOURCES];
    field_t field;
    memcpy(src, p, n);
    for (unsigned i = 0; i < d.count; i++)
      if (src[i].reserved)
        return INVALID;
    if (!render(&renderer, src, d.count, &field))
      return IO_ERROR;
    for (unsigned i = 0; i < CHANNELS; i++)
      phase[i] = field.ch[i].phase;
  } else
    return INVALID;
  return credit() && transact(TX_PHASE, 2, phase, CHANNELS) ? OK : IO_ERROR;
}
int emit(bool force)
{
  int rc = submit(force || output.gate, false, false);
  if (!rc)
    output.gate = false;
  return rc;
}
int prepare_field(void)
{
  output.valid = false;
  output.gate = false;
  return submit(true, false, true);
}
int emitter_poll(void)
{
  if (!output.valid || output.gate || carrier_sync_mode() != UMH_CARRIER_SYNC_FOLLOWER)
    return OK;
  return emit(false);
}
int fade(void)
{
  emitter_reset();
  return transact(TX_STOP, 1, NULL, 0) ? OK : IO_ERROR;
}
