#include "spatial_renderer.h"
#include "cordic.h"
#include "umh_fast_math.h"
#include <string.h>

// Renderer and CORDIC share the same lease. Only the RT owner or the
// exclusive calibration job can use this CPU-only workspace.
_Static_assert(SOURCES * 255u * 32768u < (1u << 26), "CORDIC normalization");
static CCM float re[CHANNELS], im[CHANNELS];
static CCM uint8_t phase[CHANNELS];

static float units_per_um(void)
{
  return 1024.0f * device.carrier_hz / device.sound_speed_um_per_s;
}

void renderer_init(renderer_t *r, const trims_t *t)
{
  r->trim = *t;
  r->count = 0;
  for (unsigned i = 0; i < CHANNELS; i++) {
    const position_t *p = &device.coordinates[i];
    r->x[i] = p->x_um * units_per_um();
    r->y[i] = p->y_um * units_per_um();
    r->z[i] = p->z_um * units_per_um();
    if (t->ch[i].enabled)
      r->active[r->count++] = i;
  }
}

bool render(const renderer_t *r, const source_t *points, unsigned count, field_t *out)
{
  float sx[SOURCES], sy[SOURCES], sz[SOURCES];
  if (r->count != CHANNELS)
    memset(out, 0, sizeof(*out));
  if (!count || count > SOURCES)
    return false;
  for (unsigned s = 0; s < count; s++) {
    sx[s] = points[s].p.x_um * units_per_um();
    sy[s] = points[s].p.y_um * units_per_um();
    sz[s] = points[s].p.z_um * units_per_um();
  }
  // A single phasor is already polar. Keep its centre in phase units
  // and round only after propagation, without a sin/cos -> atan2 round trip.
  if (count == 1) {
    for (unsigned j = 0; j < r->count; j++) {
      unsigned i = r->active[j];
      float dx = sx[0] - r->x[i], dy = sy[0] - r->y[i], dz = sz[0] - r->z[i];
      float distance = umh_sqrtf(dx * dx + dy * dy + dz * dz);
      unsigned level = (points[0].amp * r->trim.ch[i].gain + 127u) / 255u;
      out->ch[i].phase = points[0].phase + r->trim.ch[i].phase - (unsigned)(distance * 0.25f + 0.5f);
      out->ch[i].level = level > 128 ? 128 : level;
    }
    return true;
  }
  for (unsigned j = 0; j < r->count; j++) {
    unsigned i = r->active[j];
    // Signed Q15 accumulation is exact over the table values. Even eight
    // full-scale sources stay below 2^26 before the CORDIC normalization.
    int32_t x = 0, y = 0;
    for (unsigned s = 0; s < count; s++) {
      const source_t *p = &points[s];
      float dx = sx[s] - r->x[i], dy = sy[s] - r->y[i], dz = sz[s] - r->z[i];
      int angle = p->phase * 4 - (int)(umh_sqrtf(dx * dx + dy * dy + dz * dz) + 0.5f);
      x += p->amp * umh_fast_sin_table[(angle + UMH_FAST_TRIG_SIZE / 4) & UMH_FAST_TRIG_MASK];
      y += p->amp * umh_fast_sin_table[angle & UMH_FAST_TRIG_MASK];
    }
    re[j] = x * (1.f / (32768 * 2048));
    im[j] = y * (1.f / (32768 * 2048));
    float a = umh_hypotf(x, y) * r->trim.ch[i].gain * (1.f / (32768 * 255));
    out->ch[i].level = a > 128.f ? 128 : (uint8_t)(a + 0.5f);
  }
  if (umh_cordic_phase8_batch(re, im, phase, r->count))
    return false;
  for (unsigned j = 0; j < r->count; j++) {
    unsigned i = r->active[j];
    out->ch[i].phase = phase[j] + r->trim.ch[i].phase;
  }
  return true;
}
