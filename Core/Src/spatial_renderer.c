#include "spatial_renderer.h"
#include "cordic.h"
#include "umh_fast_math.h"
#include <string.h>

// Renderer and CORDIC share the same lease. Only the RT owner or the
// exclusive calibration job can use this CPU-only workspace.
_Static_assert(SOURCES * 255u * 32768u < (1u << 26), "CORDIC normalization");
static inline void collect(const renderer_t *r, field_t *out, unsigned i)
{
  uint8_t angle;
  uint32_t modulus = polar_read(&angle);
  // Q15 phasors shifted by 5 yield Q20 modulus. One UMULL applies
  // channel gain and rounds directly to an 8-bit physical amplitude.
  unsigned level = ((uint64_t)modulus * r->gain_q16[i] + (1ull << 35)) >> 36;
  out->ch[i].level = level > 128 ? 128 : level;
  out->ch[i].phase = angle + r->trim.ch[i].phase;
}
void renderer_init(renderer_t *r, const trims_t *t)
{
  r->trim = *t;
  r->count = 0;
  r->scale = 1024.f * device.carrier_hz / sound_speed_um_per_s;
  r->planar = true;
  for (unsigned i = 0; i < CHANNELS; i++) {
    const position_t *p = &device.coordinates[i];
    r->x[i] = p->x_um * r->scale;
    r->y[i] = p->y_um * r->scale;
    r->z[i] = p->z_um * r->scale;
    r->planar &= p->z_um == device.coordinates[0].z_um;
    r->gain_q16[i] = (65536u * t->ch[i].gain + 127) / 255;
    if (t->ch[i].enabled)
      r->active[r->count++] = i;
  }
}

bool render(const renderer_t *r, const source_t *points, unsigned count, field_t *out)
{
  float sx[SOURCES], sy[SOURCES], sz[SOURCES], z2[SOURCES];
  if (r->count != CHANNELS)
    memset(out, 0, sizeof(*out));
  if (!count || count > SOURCES)
    return false;
  for (unsigned s = 0; s < count; s++) {
    sx[s] = points[s].p.x_um * r->scale;
    sy[s] = points[s].p.y_um * r->scale;
    sz[s] = points[s].p.z_um * r->scale;
    float dz = sz[s] - r->z[0];
    z2[s] = dz * dz;
  }
  // A single phasor is already polar. Keep its centre in phase units
  // and round only after propagation, without a sin/cos -> atan2 round trip.
  if (count == 1) {
    for (unsigned j = 0; j < r->count; j++) {
      unsigned i = r->active[j];
      float dx = sx[0] - r->x[i], dy = sy[0] - r->y[i], dz = sz[0] - r->z[i];
      float distance = umh_sqrtf(dx * dx + dy * dy + (r->planar ? z2[0] : dz * dz));
      unsigned level = (points[0].amp * r->gain_q16[i] + 32768) >> 16;
      out->ch[i].phase =
          points[0].phase + r->trim.ch[i].phase - (unsigned)(distance * 0.25f + 0.5f);
      out->ch[i].level = level > 128 ? 128 : level;
    }
    return true;
  }
  polar_begin();
  unsigned prev = 0;
  for (unsigned j = 0; j < r->count; j++) {
    unsigned i = r->active[j];
    // Signed Q15 accumulation is exact over the table values. Even eight
    // full-scale sources stay below 2^26 before the CORDIC normalization.
    int32_t x = 0, y = 0;
    for (unsigned s = 0; s < count; s++) {
      const source_t *p = &points[s];
      float dx = sx[s] - r->x[i], dy = sy[s] - r->y[i], dz = sz[s] - r->z[i];
      int angle =
          p->phase * 4 - (int)(umh_sqrtf(dx * dx + dy * dy + (r->planar ? z2[s] : dz * dz)) + 0.5f);
      x += p->amp * umh_fast_sin_table[(angle + UMH_FAST_TRIG_SIZE / 4) & UMH_FAST_TRIG_MASK];
      y += p->amp * umh_fast_sin_table[angle & UMH_FAST_TRIG_MASK];
    }
    if (j)
      collect(r, out, prev);
    polar_write(x, y);
    prev = i;
  }
  if (r->count)
    collect(r, out, prev);
  return true;
}
