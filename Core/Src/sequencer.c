#include "engine.h"
#include "umh_fast_math.h"
#include "umh_utils.h"
#include <math.h>
#include <string.h>

typedef struct {
  sequence_t cfg;
  source_t kernel[SOURCES];
  unsigned base, size, written, stride;
} bank_t;
static CCM struct {
  bank_t live, next;
  uint32_t due, remainder, last, loops, ease;
  // Q32 fractional steps avoid a stalled trajectory late in a long image.
  uint64_t segment, increment, residue, denominator, carry;
  float kernel[SOURCES][3];
  uint16_t scale_carry;
  int cached;
  bool identity, uniform;
  float rate, goal;
  float matrix[3][3], offset[3], position[3], velocity[3];
  bool playing, tracking, first;
} seq;

bool sequence_due(uint32_t now)
{
  return seq.playing && (seq.first || (int32_t)(now - seq.due) >= 0);
}
bool sequence_active(void) { return seq.live.size != 0; }
void sequence_clear(void)
{
  memset(&seq, 0, sizeof seq);
  for (int i = 0; i < 3; i++)
    seq.matrix[i][i] = 1;
  seq.rate = seq.goal = 1;
  seq.identity = true;
}
static float rotate(unsigned i, position_t p);
static void rotate_kernel(void)
{
  for (unsigned k = 0; k < seq.live.cfg.kernel; k++)
    for (unsigned i = 0; i < 3; i++)
      seq.kernel[k][i] = rotate(i, seq.live.kernel[k].p);
}
static unsigned segments(sequence_t c)
{
  return c.count - ((c.options & HOLD_LAST) && c.count > 1);
}
static void transform(transform_t t)
{
  float *r = seq.matrix[0], *s = seq.matrix[1], *u = seq.matrix[2];
  float x = t.mdeg[0] * (UMH_PI / 180000), y = t.mdeg[1] * (UMH_PI / 180000),
        z = t.mdeg[2] * (UMH_PI / 180000);
  float a = cosf(x), b = sinf(x), c = cosf(y), d = sinf(y), e = cosf(z), f = sinf(z);
  r[0] = e * c;
  r[1] = e * d * b - f * a;
  r[2] = e * d * a + f * b;
  s[0] = f * c;
  s[1] = f * d * b + e * a;
  s[2] = f * d * a - e * b;
  u[0] = -d;
  u[1] = c * b;
  u[2] = c * a;
  seq.offset[0] = t.offset.x_um;
  seq.offset[1] = t.offset.y_um;
  seq.offset[2] = t.offset.z_um;
  seq.identity = !(t.mdeg[0] || t.mdeg[1] || t.mdeg[2]);
  rotate_kernel();
}
static int begin(const uint8_t *p, unsigned n)
{
  bank_t b = {0};
  if (n < sizeof(sequence_t))
    return INVALID;
  memcpy(&b.cfg, p, sizeof b.cfg);
  sequence_t c = b.cfg;
  if (!c.count || !c.hz || c.hz > 10000 || c.step_us < 25 || c.step_us > 1000000000 ||
      c.options & ~31u || c.interpolation > SPLINE)
    return INVALID;
  if (c.kind == SPACE) {
    if (!c.kernel || c.kernel > SOURCES)
      return INVALID;
    b.stride = sizeof(node_t);
  } else {
    if (c.kind > PHASE || c.kernel || c.interpolation == SPLINE || c.max_speed || c.max_accel ||
        (c.options & COLOR))
      return INVALID;
    b.stride = c.kind == RAW ? 168 : 84;
  }
  if (n != sizeof c + sizeof(source_t) * c.kernel)
    return INVALID;
  memcpy(b.kernel, p + sizeof c, n - sizeof c);
  for (unsigned i = 0; i < c.kernel; i++)
    if (b.kernel[i].reserved)
      return INVALID;
  b.size = c.count * b.stride;
  if (b.size > ARENA_BYTES - seq.live.size)
    return BUSY;
  // Live and staging grow from opposite ends. A new image only becomes
  // visible after the last byte and an explicit PLAY.
  b.base = seq.live.base ? 0 : ARENA_BYTES - b.size;
  seq.next = b;
  mode = SEQUENCE;
  return OK;
}
int sequence_command(unsigned op, const uint8_t *p, unsigned n)
{
  if (op == SEQ_BEGIN)
    return begin(p, n);
  if (mode != SEQUENCE)
    return BUSY;
  bank_t *b = &seq.next;
  switch (op) {
  case SEQ_WRITE: {
    uint32_t off;
    if (n <= 4)
      return INVALID;
    memcpy(&off, p, 4);
    if (off != b->written || n - 4 > b->size - b->written)
      return INVALID;
    memcpy(arena.bytes + b->base + off, p + 4, n - 4);
    b->written += n - 4;
    break;
  }
  case SEQ_PLAY: {
    if (n || !b->size || b->written != b->size)
      return NOT_READY;
    bool keep = seq.live.size && (b->cfg.options & KEEP_PHASE);
    seq.segment = keep ? seq.segment * segments(b->cfg) / segments(seq.live.cfg) : 0;
    if (!keep) {
      seq.tracking = false;
      seq.rate = seq.goal = 1;
      seq.ease = 0;
      memset(seq.velocity, 0, sizeof seq.velocity);
    }
    seq.live = *b;
    *b = (bank_t){0};
    seq.playing = true;
    rotate_kernel();
    seq.cached = -1;
    seq.denominator = (uint64_t)seq.live.cfg.hz * seq.live.cfg.step_us;
    seq.increment = (1000000ull << 32) / seq.denominator;
    seq.residue = (1000000ull << 32) % seq.denominator;
    seq.carry = 0;
    seq.scale_carry = 0;
    seq.loops = 0;
    seq.first = true;
    output_options(255, seq.live.cfg.options & LINEARIZE);
    break;
  }
  case SEQ_RATE: {
    rate_t r;
    if (n != sizeof r)
      return INVALID;
    memcpy(&r, p, n);
    if (r.scale_q16 > 16 * 65536 || r.ease_ms > 60000)
      return INVALID;
    seq.goal = r.scale_q16 / 65536.f;
    seq.ease = r.ease_ms * 1000;
    if (!seq.ease)
      seq.rate = seq.goal;
    break;
  }
  case SEQ_TRANSFORM: {
    transform_t t;
    if (n != sizeof t)
      return INVALID;
    memcpy(&t, p, n);
    transform(t);
    break;
  }
  case SEQ_TARGET:
    if (seq.live.cfg.kind != SPACE || seq.live.cfg.count != 1 || n != sizeof(node_t))
      return INVALID;
    memcpy(arena.bytes + seq.live.base, p, n);
    break;
  default:
    return UNSUPPORTED;
  }
  return OK;
}
static const uint8_t *at(int j)
{
  const bank_t *b = &seq.live;
  int count = b->cfg.count;
  if (b->cfg.options & HOLD_LAST)
    j = j < 0 ? 0 : j >= count ? count - 1 : j;
  return arena.bytes + b->base + ((j + count) % count) * b->stride;
}
static float blend(float a, float b, float t) { return a + (b - a) * t; }
// Use the high 16 fractional bits directly. Products fit in a signed
// 32-bit word. Half-way phase offsets round away from zero.
static void aperture(int j, unsigned t)
{
  field_t *raw = &target.field;
  const uint8_t *a = at(j), *b = at(j + 1);
  unsigned step = seq.live.cfg.kind == RAW ? 2 : 1;
  if (seq.cached != j) {
    seq.cached = j;
    seq.uniform = true;
    if (step == 2)
      for (unsigned i = 1; i < CHANNELS; i++)
        if (a[2 * i + 1] != a[1] || b[2 * i + 1] != b[1]) {
          seq.uniform = false;
          break;
        }
  }
  uint8_t common = step == 1 ? 128 : a[1] + (((b[1] - a[1]) * (int)t + 32768) >> 16);
  for (unsigned i = 0; i < CHANNELS; i++, a += step, b += step) {
    int delta = (int8_t)(*b - *a);
    raw->ch[i].phase = *a + ((delta * (int)t + 32768 - (delta < 0)) >> 16);
    raw->ch[i].level = seq.uniform ? common : a[1] + (((b[1] - a[1]) * (int)t + 32768) >> 16);
  }
  if (seq.live.cfg.options & CALIBRATED)
    calibrate_field();
}
static void limit(float v[3], float max)
{
  float norm = umh_sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (max && norm > max)
    for (int i = 0; i < 3; i++)
      v[i] *= max / norm;
}
static void track(float pos[3], float dt)
{
  sequence_t c = seq.live.cfg;
  if (!seq.tracking) {
    memcpy(seq.position, pos, sizeof seq.position);
    seq.tracking = true;
    return;
  }
  if (dt > 0) {
    float v[3];
    float error = 0;
    for (int i = 0; i < 3; i++) {
      v[i] = pos[i] - seq.position[i];
      error += v[i] * v[i];
    }
    if (c.max_accel)
      limit(v, dt * umh_sqrtf(2.f * c.max_accel * umh_sqrtf(error)));
    limit(v, c.max_speed * dt);
    for (int i = 0; i < 3; i++)
      v[i] = v[i] / dt - seq.velocity[i];
    limit(v, c.max_accel * dt);
    for (int i = 0; i < 3; i++) {
      seq.velocity[i] += v[i];
      seq.position[i] += dt * seq.velocity[i];
    }
  }
  memcpy(pos, seq.position, sizeof seq.position);
}
static float rotate(unsigned i, position_t p)
{
  if (seq.identity)
    return i == 0 ? p.x_um : i == 1 ? p.y_um : p.z_um;
  const float *m = seq.matrix[i];
  return m[0] * p.x_um + m[1] * p.y_um + m[2] * p.z_um;
}
static int32_t coord(float v)
{
  return v > 2e9f ? 2000000000 : v < -2e9f ? -2000000000 : (int32_t)v;
}
static bool spatial(int j, float t, float dt)
{
  node_t a[4];
  bool spline = seq.live.cfg.interpolation == SPLINE;
  for (int k = spline ? 0 : 1; k < (spline ? 4 : 3); k++)
    memcpy(a + k, at(j + k - 1), sizeof(node_t));
  sequence_t c = seq.live.cfg;
  float pos[3];
  for (int i = 0; i < 3; i++) {
    float x = rotate(i, a[1].p), y = rotate(i, a[2].p);
    float v = blend(x, y, t);
    if (c.interpolation == SPLINE) {
      float w = rotate(i, a[0].p), z = rotate(i, a[3].p);
      v = x + 0.5f * t * (y - w + t * (2 * w - 5 * x + 4 * y - z + t * (3 * (x - y) + z - w)));
    }
    pos[i] = v + seq.offset[i];
  }
  if (c.max_speed || c.max_accel)
    track(pos, dt);
  if (c.options & COLOR)
    target.rgb = (rgb_t){blend(a[1].rgb.r, a[2].rgb.r, t), blend(a[1].rgb.g, a[2].rgb.g, t),
                         blend(a[1].rgb.b, a[2].rgb.b, t)};
  float amp = blend(a[1].amp, a[2].amp, t);
  source_t src[SOURCES];
  for (unsigned i = 0; i < c.kernel; i++) {
    source_t q = seq.live.kernel[i];
    src[i] = q;
    src[i].amp = amp * q.amp * (1.f / 255.f) + 0.5f;
    src[i].p = (position_t){coord(pos[0] + seq.kernel[i][0]), coord(pos[1] + seq.kernel[i][1]),
                            coord(pos[2] + seq.kernel[i][2])};
  }
  return render(&renderer, src, c.kernel, &target.field);
}
static bool compose(uint32_t dt)
{
  sequence_t c = seq.live.cfg;
  int j = seq.segment >> 32;
  uint32_t fraction = c.interpolation == STEP ? 0 : (uint32_t)seq.segment;
  if (c.kind == SPACE)
    return spatial(j, fraction * (1.f / 4294967296.f), dt * 1e-6f);
  aperture(j, fraction >> 16);
  return true;
}
uint32_t sequence_tick(uint32_t now)
{
  if (!seq.playing)
    return emitter_poll() ? 0 : UINT32_MAX;
  sequence_t c = seq.live.cfg;
  unsigned ticks_due = !seq.first;
  if (seq.first) {
    seq.due = seq.last = now;
    seq.remainder = 0;
    seq.first = false;
  }
  if ((int32_t)(seq.due - now) > 0)
    return emitter_poll() ? 0 : seq.due - now;
  // Keep deadlines on floor(tick * 1 MHz / hz), independent of wake-up
  // jitter. A whole number of seconds always contains exactly hz ticks/s.
  uint32_t dt = now - seq.last;
  seq.last = now;
  uint32_t behind = now - seq.due;
  if (behind >= 1000000u / c.hz) {
    uint64_t ticks = ((uint64_t)behind + 1) * c.hz - 1 - seq.remainder;
    unsigned late = ticks / 1000000u;
    if (late) {
      uint64_t advance = (uint64_t)late * 1000000u + seq.remainder;
      seq.due += advance / c.hz;
      seq.remainder = advance % c.hz;
      missed_frames(late);
      ticks_due += late;
    }
  }
  seq.remainder += 1000000u;
  seq.due += seq.remainder / c.hz;
  seq.remainder %= c.hz;
  if (seq.ease) {
    unsigned d = dt > seq.ease ? seq.ease : dt;
    seq.rate = blend(seq.rate, seq.goal, (float)d / seq.ease);
    seq.ease -= d;
  }
  const uint64_t cycle = (uint64_t)segments(c) << 32;
  uint64_t advance = seq.increment * ticks_due;
  seq.carry += seq.residue * ticks_due;
  if (seq.carry >= seq.denominator) {
    uint64_t extra = ticks_due == 1 ? 1 : seq.carry / seq.denominator;
    advance += extra;
    seq.carry -= extra * seq.denominator;
  }
  if (seq.rate != 1.f) {
    uint32_t scale = seq.rate * 65536.f + 0.5f;
    uint64_t scaled = (advance & 65535) * scale + seq.scale_carry;
    seq.scale_carry = scaled;
    advance = (advance >> 16) * scale + (scaled >> 16);
  }
  seq.segment += advance;
  if (seq.segment >= cycle) {
    unsigned wraps = seq.segment / cycle;
    seq.segment -= wraps * cycle;
    if (c.loops && wraps >= c.loops - seq.loops) {
      seq.playing = false;
      seq.segment = (uint64_t)(c.count - 1) << 32;
      if (!(c.options & HOLD_LAST)) {
        int rc = fade();
        sequence_clear();
        mode = IDLE;
        return rc ? 0 : UINT32_MAX;
      }
    } else
      seq.loops += wraps;
  }
  if (!compose(dt) || emit(false))
    return 0;
  return seq.due - now;
}
int sequence_arm(void)
{
  if (!compose(0))
    return IO_ERROR;
  return prepare_field();
}
void sequence_release(uint32_t now)
{
  seq.first = false;
  seq.last = now;
  seq.due = now + 1000000u / seq.live.cfg.hz;
  seq.remainder = 1000000u % seq.live.cfg.hz;
}
