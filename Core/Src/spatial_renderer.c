#include "spatial_renderer.h"
#include "cordic.h"
#include "umh_fast_math.h"
#include <string.h>

// Renderer and CORDIC share the same lease. Only the RT owner or the
// exclusive calibration job can use this CPU-only workspace.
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
  memset(out, 0, sizeof(*out));
  if (!count || count > SOURCES)
    return false;
  for (unsigned s = 0; s < count; s++) {
    sx[s] = points[s].p.x_um * units_per_um();
    sy[s] = points[s].p.y_um * units_per_um();
    sz[s] = points[s].p.z_um * units_per_um();
  }
  for (unsigned j = 0; j < r->count; j++) {
    unsigned i = r->active[j];
    float x = 0, y = 0;
    for (unsigned s = 0; s < count; s++) {
      const source_t *p = &points[s];
      float dx = sx[s] - r->x[i], dy = sy[s] - r->y[i], dz = sz[s] - r->z[i];
      int angle = (p->phase + r->trim.ch[i].phase) * 4 - (int)umh_sqrtf(dx * dx + dy * dy + dz * dz);
      x += p->amp * umh_fast_cos_q10(angle);
      y += p->amp * umh_fast_sin_q10(angle);
    }
    // At most eight 8-bit sources. Keep both CORDIC arguments inside Q1.31.
    re[j] = x / 2048.f;
    im[j] = y / 2048.f;
    float a = umh_hypotf(x, y) * r->trim.ch[i].gain / 255.f;
    out->ch[i].level = a > 128.f ? 128 : (uint8_t)(a + 0.5f);
  }
  if (umh_cordic_phase8_batch(re, im, phase, r->count))
    return false;
  for (unsigned j = 0; j < r->count; j++)
    out->ch[r->active[j]].phase = phase[j];
  return true;
}
