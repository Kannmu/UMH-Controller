#include "us_calibration.h"
#include "cordic.h"
#include "umh_utils.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

arena_t arena;
static unsigned commits, errors, probes;
static bool silent, abort_job, drop_focus;
static unsigned weak_mics, focus_loss;
static bool noisy_side, sparse_side, faint_side;
static float peak_hz;
static float height = 120.f;
void fault(uint32_t f) { errors |= f; }
bool cancelled(void) { return abort_job; }
bool profile_commit(profile_t *p, const trims_t *t)
{
  p->trim = *t;
  p->generation++;
  commits++;
  return true;
}
int umh_cordic_sincos_batch(const float *a, float *s, float *c, uint32_t n)
{
  for (unsigned i = 0; i < n; i++) {
    float x = a[i];
    s[i] = sinf(x);
    c[i] = cosf(x);
  }
  return 0;
}
int umh_cordic_phase_batch(const float *x, const float *y, float *a, uint32_t n)
{
  for (unsigned i = 0; i < n; i++)
    a[i] = atan2f(y[i], x[i]);
  return 0;
}
static int32_t x_in, y_in;
static bool pending;
void polar_begin(void) { assert(!pending); }
void polar_write(int32_t x, int32_t y)
{
  assert(!pending);
  pending = true;
  x_in = x;
  y_in = y;
}
uint32_t polar_read(uint8_t *phase)
{
  assert(pending);
  pending = false;
  *phase = lround(atan2(y_in, x_in) * 256 / UMH_TWO_PI);
  return lround(hypot(x_in, y_in) * 32);
}
// A parallel reflector above the transducer faces. Microphone phasors
// differ, odd/even emitters have opposite errors, channel 7 has no response.
int measure(const field_t *f, const sense_t *s, uint32_t burst, uint32_t hz)
{
  static const float mx[] = {-43.305f, 43.298f, 0, -.004f}, my[] = {24.994f, 24.994f, 0, -49.994f};
  int16_t *iq = arena.solver.capture.iq;
  assert(s->flags == 0 && s->count <= 64 && burst >= (1e6f / hz) * (s->start + s->count * s->width));
  probes++;
  memset(iq, 0, sizeof arena.solver.capture.iq);
  unsigned active = 0;
  for (unsigned i = 0; i < CHANNELS; i++) {
    assert(f->ch[i].level <= 16);
    active += f->ch[i].level != 0;
  }
  assert(active == 1 || active == 3);
  if (silent || (drop_focus && active == 3))
    return 0;
  for (unsigned m = 0; m < 4; m++)
    for (unsigned ch = 0; ch < CHANNELS; ch++) {
      if (!f->ch[ch].level || ch == 7)
        continue;
      if (active == 3 && (focus_loss & (1u << m)))
        continue;
      position_t p = device.coordinates[ch];
      float dx = .001f * p.x_um - mx[m], dy = .001f * p.y_um - my[m];
      float z = 2 * height + 7.f;
      float d = sqrtf(dx * dx + dy * dy + z * z);
      float angle = UMH_TWO_PI * (d * hz / 343000.f + f->ch[ch].phase / 256.f) + m * .35f +
                    ((ch & 1) ? .45f : -.45f);
      if (weak_mics & (1u << m))
        angle += ch * 2.f;
      if (m == 3 && noisy_side)
        angle += ch * 2.f;
      if (m == 3 && sparse_side && hypotf(.001f * p.x_um, .001f * p.y_um) > 21.f)
        continue;
      float onset = d / .343f + 95.f;
      for (unsigned g = 0; g < s->count; g++) {
        float t = (1e6f / hz) * (s->start + g * s->step);
        float a = f->ch[ch].level * 2.f * fminf(1.f, fmaxf(0.f, .5f + (t - onset) / 35.f));
        float x = ((float)hz - peak_hz) / 650.f;
        if (peak_hz)
          a *= (40000.f / hz) / (1 + x * x);
        if (weak_mics & (1u << m))
          a /= 24.f;
        if (m == 3 && faint_side)
          a /= 5.f;
        iq[8 * g + m] += lroundf(a * cosf(angle));
        iq[8 * g + m + 4] += lroundf(a * sinf(angle));
      }
    }
  return 0;
}
static void test_renderer(void)
{
  renderer_t r;
  trims_t trim = {0};
  for (unsigned i = 0; i < CHANNELS; i++)
    trim.ch[i] = (trim_t){3 * i, 255 - i, i != 7};
  renderer_init(&r, &trim);
  field_t out;
  source_t src[SOURCES];
  for (int i = 0; i < SOURCES; i++)
    src[i] = (source_t){{1000 * (i - 1), 2300 * i, 80200 + i * 300}, 24 + i, 17 * i, 0};
  const double turn = 2 * acos(-1.0);
  for (unsigned n = 1; n <= SOURCES; n++) {
    memset(&out, 255, sizeof out);
    assert(render(&r, src, n, &out));
    for (unsigned i = 0; i < CHANNELS; i++) {
      position_t p = device.coordinates[i];
      trim_t t = trim.ch[i];
      double x = 0, y = 0;
      for (unsigned j = 0; j < n; j++) {
        double dx = src[j].p.x_um - p.x_um, dy = src[j].p.y_um - p.y_um;
        double dz = src[j].p.z_um - p.z_um;
        double theta =
            turn * ((src[j].phase + t.phase) / 256.0 - sqrt(dx * dx + dy * dy + dz * dz) / 8575);
        x += src[j].amp * cos(theta);
        y += src[j].amp * sin(theta);
      }
      double level = fmin(128, hypot(x, y) * t.gain / 255) * t.enabled;
      assert(fabs(level - out.ch[i].level) < 1);
      if (level > 3)
        assert(fabs(remainder(out.ch[i].phase - atan2(y, x) * 256 / turn, 256)) < 2);
    }
  }
  puts("PASS 1..8 sources against double precision reference, trims and disabled channel");
}
int main(void)
{
  test_renderer();
  profile_t p = {0};
  cal_status_t c = {0};
  us_calibration_run(&p, &c);
  printf("Synthetic mirror: %.2f mm, %.2f deg, %.2f dB, %u probes, flags=%u\n", c.distance_mm,
         c.rms_deg, c.gain_db, probes, c.quality);
  assert(c.state == US_CAL_OK && commits == 1 && !errors && probes == 976);
  assert(fabsf(c.distance_mm - 120) < 2 && c.rms_deg < 5 && c.gain_db > 0);
  assert(c.dead == 1 && c.bad[0] == 128 && !p.trim.ch[7].enabled);
  for (unsigned i = 0; i < CHANNELS; i++)
    if (i != 7) {
      assert(p.trim.ch[i].enabled && c.amplitude[i] > 100);
      assert(abs((int8_t)p.trim.ch[i].phase - ((i & 1) ? -18 : 18)) < 6);
    }
  // Check a noisy receiver, not just exact silence: its base/echo ratio
  // looks excellent but it must contribute neither phase nor verification.
  height = 95.f;
  weak_mics = 2;
  probes = 0;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_OK && commits == 2 && !errors && probes == 912);
  assert(fabsf(c.distance_mm - height) < 2 && c.rms_deg < 5 && c.gain_db > 0);
  weak_mics = 0;
  for (height = 45.f; height < 250.f; height += 200.f) {
    c = (cal_status_t){0};
    us_calibration_run(&p, &c);
    assert(c.state == US_CAL_OK && fabsf(c.distance_mm - height) < 2 && c.rms_deg < 5);
  }
  assert(commits == 4 && !errors);
  height = 95.f;
  weak_mics = 7;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_FAIL && (c.quality & CAL_Q_MICS) && commits == 4);
  assert(c.receivers == 0x88);
  weak_mics = 3;
  sparse_side = true; // covers the central blind spot but too few shared emitters
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.receivers == 0x8c && c.quality == CAL_Q_COUPLING && commits == 4);
  sparse_side = false;
  faint_side = true;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.receivers == 0x8c && c.quality == CAL_Q_COUPLING && commits == 4);
  faint_side = false;
  noisy_side = true;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.quality == CAL_Q_FIT && commits == 4);
  noisy_side = false;
  focus_loss = 8;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.quality == CAL_Q_VERIFY && commits == 4);
  focus_loss = 0;
  weak_mics = 0;
  probes = 0;
  drop_focus = true;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_FAIL && (c.quality & CAL_Q_VERIFY) && commits == 4);
  drop_focus = false;
  silent = true;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_FAIL && (c.quality & CAL_Q_GEOM) && commits == 4 &&
         (errors & FAULT_CAL));
  silent = false;
  abort_job = true;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_FAIL && commits == 4);
  abort_job = false;
  weak_mics = 3;
  probes = errors = 0;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_OK && c.receivers == 0x8c && commits == 5 && !errors && probes == 848);
  assert(c.dead == 1 && c.rms_deg < 5 && c.gain_db > 0);
  for (unsigned i = 0; i < CHANNELS; ++i)
    if (i != 7)
      assert(abs((int8_t)p.trim.ch[i].phase - ((i & 1) ? -18 : 18)) < 6);
  puts("PASS dual RX coverage, signal floor, shared phase, independent focus and commit");
  puts("PASS mirror fit, focus, bad channel, weak receivers, missing focus, weak echo and cancellation");
  resonance_t r = {0};
  peak_hz = 38200;
  weak_mics = 0;
  trims_t old = p.trim;
  assert(resonance_run(&p, &r, true) && p.hz == 0 && commits == 5);
  printf("Simulated peak = %u Hz, %.2f vs %.2f\n", r.best_hz, r.peak, r.nominal);
  r = (resonance_t){0};
  assert(resonance_run(&p, &r, false) && abs((int)p.hz - 38200) <= 25 && commits == 6);
  assert(!memcmp(&p.trim, &old, sizeof old));
  carrier_hz = p.hz;
  c = (cal_status_t){0};
  us_calibration_run(&p, &c);
  assert(c.state == US_CAL_OK && commits == 7 && p.hz == carrier_hz);
  silent = true;
  r = (resonance_t){0};
  assert(!resonance_run(&p, &r, false) && r.quality == CAL_Q_GEOM && commits == 7);
  silent = false;
  abort_job = true;
  assert(!resonance_run(&p, &r, false) && commits == 7 && p.hz == carrier_hz);
  puts("PASS sweep, dry run, trim retention, retuned mirror, silence and cancel");
  return 0;
}
