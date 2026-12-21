// Axial specular echo solver. sys_ops owns the Arena until RT acknowledges
// the final release. Even the differential probes use the public gate engine.
#include "us_calibration.h"
#include "umh_fast_math.h"
#include "umh_utils.h"
#include "cordic.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#define CAL_CHANNELS CHANNELS
#define CAL_MICS 4
#define CAL_SRC_Z_MM 7.0f
static float cal_k_wave_mm, period_us;
static uint32_t probe_hz;
static void probe_frequency(uint32_t hz)
{
  probe_hz = hz;
  period_us = 1e6f / hz;
}
static const umh_device_profile_t *cal_profile;
static const float cal_mic_x_mm[CAL_MICS] = {-43.305f, 43.298f, 0.000f, -0.004f};
static const float cal_mic_y_mm[CAL_MICS] = {24.994f, 24.994f, 0.000f, -49.994f};
static float cal_rho_re[CAL_MICS]; /* microphone phasor rho_m */
static float cal_rho_im[CAL_MICS];

/* Magnitude-valid pairs as a 4x84 bitmap; the fit only tests each pair a few
 * times per iteration, and 42 bytes beats 336 bytes of byte flags. */
#define CAL_PAIR_WORDS ((CAL_MICS * CAL_CHANNELS + 31u) / 32u)
static uint32_t cal_pair_valid_bits[CAL_PAIR_WORDS];

static __attribute__((always_inline)) inline uint8_t cal_pair_valid(uint8_t m, uint8_t i)
{
  uint16_t index = (uint16_t)m * CAL_CHANNELS + i;
  return (uint8_t)((cal_pair_valid_bits[index >> 5u] >> (index & 31u)) & 1u);
}

static __attribute__((always_inline)) inline void cal_pair_mark(uint8_t m, uint8_t i, uint8_t valid)
{
  uint16_t index = (uint16_t)m * CAL_CHANNELS + i;
  uint32_t mask = 1u << (index & 31u);
  uint32_t *word = &cal_pair_valid_bits[index >> 5u];
  if (valid != 0u)
    *word |= mask;
  else
    *word &= ~mask;
}

static void cal_report(us_cal_progress_cb_t cb, void *context, uint8_t state, uint8_t progress)
{
  if (cb != NULL)
    cb(state, progress, context);
}

static float cal_wrap_pi(float x)
{
  if (x > UMH_PI || x < -UMH_PI) {
    float k = x * (1.0f / UMH_TWO_PI);
    int32_t n = (k >= 0.0f) ? (int32_t)(k + 0.5f) : (int32_t)(k - 0.5f);
    x -= (float)n * UMH_TWO_PI;
  }
  return x;
}

static float cal_deg(float rad) { return rad * (180.0f / UMH_PI); }
static uint32_t cal_mix32(uint64_t *state)
{
  uint64_t z = (*state += 0x9E3779B97F4A7C15ull);
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return (uint32_t)(z ^ (z >> 31));
}

static float cal_direct_path_mm(uint8_t mic, uint8_t channel)
{
  float px = (float)cal_profile->coordinates[channel].x_um * 0.001f;
  float py = (float)cal_profile->coordinates[channel].y_um * 0.001f;
  float dx = px - cal_mic_x_mm[mic];
  float dy = py - cal_mic_y_mm[mic];
  return umh_sqrtf(dx * dx + dy * dy + CAL_SRC_Z_MM * CAL_SRC_Z_MM);
}
static __attribute__((always_inline)) inline void cal_normalize_phasor(float *re, float *im)
{
  float mag2 = (*re) * (*re) + (*im) * (*im);
  if (mag2 > 1.0e-30f) {
    float inv = 1.0f / umh_sqrtf(mag2);
    *re *= inv;
    *im *= inv;
  } else {
    /* Same convention as atan2(0, 0): a zero sum becomes phase zero. */
    *re = 1.0f;
    *im = 0.0f;
  }
}

#define CAL_ECHO_LEVEL 16u
#define CAL_ECHO_REPEATS 4u /* opposite-phase pairs */
#define CAL_ECHO_A_START 8u          /* A profile: 200 .. 1775 us nominal           */
#define CAL_ECHO_A_GATES 64u
#define CAL_ECHO_A_CHANNELS 6u
#define CAL_ECHO_ONSET_LAT_US 95.0f /* t50 detector latency (bench)        */
#define CAL_ECHO_B_GATES 16u
#define CAL_ECHO_B_WIDTH 2u /* nominal 50 us                         */
#define CAL_ECHO_B_PRE 14u  /* nominal 350 us lead             */
#define CAL_ECHO_CONE_H_MM 60.0f
#define CAL_ECHO_MIN_RD_MM 14.0f
#define CAL_ECHO_BASE_RATIO 0.6f
#define CAL_ECHO_DEAD_FRACTION 0.15f
#define CAL_ECHO_MIN_MAG 3.0f
#define CAL_ECHO_V_MIN_MM 40.0f
#define CAL_ECHO_V_MAX_MM 250.0f
#define CAL_ECHO_ITERS 30u
#define CAL_ECHO_PASS_COVERED 70u
#define CAL_ECHO_PASS_MIC_PAIRS 10u
#define CAL_DUAL_MIN_MAG (3.f * CAL_ECHO_MIN_MAG)
#define CAL_DUAL_MIN_SHARED 24u
#define CAL_DUAL_MAX_SD_DEG 20.f
#define CAL_ECHO_PASS_SD_DEG 35.0f
#define CAL_ECHO_PASS_DEAD 8u
#define CAL_ECHO_VERIFY_LEVEL 8u
#define CAL_ECHO_VERIFY_CHANNELS 3u /* 3 x level 8 keeps the mic linear    */
#define CAL_ECHO_VERIFY_SETS 4u     /* per microphone                      */
#define CAL_ECHO_VERIFY_MIN_DB (-0.5f)
static uint8_t cal_echo_dead[CAL_CHANNELS];
static uint8_t cal_echo_n[CAL_CHANNELS];

typedef struct {
  float v_mm;     /* emitter plane -> reflector */
  float t_on_us;  /* echo t50 for h = 30 mm     */
  uint16_t start; /* B gate start (turns) */
  uint16_t quiet_ms;
  uint16_t base_mask; /* gates averaged as baseline */
  uint16_t echo_mask; /* gates averaged as echo     */
} cal_echo_plan_t;

static float cal_hdist_mm(uint8_t mic, uint8_t channel)
{
  float dx = (float)cal_profile->coordinates[channel].x_um * 0.001f - cal_mic_x_mm[mic];
  float dy = (float)cal_profile->coordinates[channel].y_um * 0.001f - cal_mic_y_mm[mic];
  return umh_sqrtf(dx * dx + dy * dy);
}

static float cal_echo_path_mm(float h, float v_mm)
{
  float z = 2.0f * v_mm + CAL_SRC_Z_MM;
  return umh_sqrtf(h * h + z * z);
}

/* In-place ascending sort of a short float list; returns the median. */
static float cal_sort_median(float *x, uint16_t n)
{
  uint16_t i, j;
  if (n == 0u)
    return 0.0f;
  for (i = 1u; i < n; ++i) {
    float v = x[i];
    j = i;
    while (j > 0u && x[j - 1u] > v) {
      x[j] = x[j - 1u];
      --j;
    }
    x[j] = v;
  }
  return ((n & 1u) != 0u) ? x[n / 2u] : 0.5f * (x[n / 2u - 1u] + x[n / 2u]);
}

/* t50 of the echo step in a [gate][mic][I,Q] one-cycle profile, in gates. */
static float cal_echo_onset(const float *prof, uint8_t mic, float *peak)
{
  float dev[CAL_ECHO_A_GATES];
  float mx = 0.0f;
  uint8_t g, k;
  for (g = 0u; g < CAL_ECHO_A_GATES; ++g) {
    float br = 0.0f, bi = 0.0f, dr, di;
    dev[g] = 0.0f;
    if (g < 6u)
      continue;
    for (k = (uint8_t)(g - 6u); k < (uint8_t)(g - 3u); ++k) {
      br += prof[(uint32_t)k * 8u + mic * 2u];
      bi += prof[(uint32_t)k * 8u + mic * 2u + 1u];
    }
    dr = prof[(uint32_t)g * 8u + mic * 2u] - br * (1.0f / 3.0f);
    di = prof[(uint32_t)g * 8u + mic * 2u + 1u] - bi * (1.0f / 3.0f);
    dev[g] = umh_sqrtf(dr * dr + di * di);
    if (dev[g] > mx)
      mx = dev[g];
  }
  *peak = mx;
  if (mx <= 0.0f)
    return -1.0f;
  for (g = 6u; g < CAL_ECHO_A_GATES; ++g) {
    if (dev[g] >= 0.5f * mx) {
      float frac =
          (dev[g] > dev[g - 1u]) ? (0.5f * mx - dev[g - 1u]) / (dev[g] - dev[g - 1u]) : 1.0f;
      return (float)(g - 1u) + frac;
    }
  }
  return -1.0f;
}

// Each profile is contiguous. Two carrier periods cover the FPGA build and
// swap; leave ten and stop driving as soon as the final gate has settled.
static int differential(field_t *f, uint16_t start, uint8_t width, uint8_t count,
                        uint16_t quiet_ms, float *out, unsigned pairs)
{
  sense_t config = {start, width, width, count, 0, 0};
  uint32_t burst_us = (uint32_t)ceilf((start + width * count + 10u) * period_us);
  const int16_t *iq = arena.solver.capture.iq;
  memset(out, 0, count * 8 * sizeof(float));
  for (unsigned r = 0; r < 2u * pairs; r++) {
    if (measure(f, &config, burst_us, probe_hz))
      return -1;
    float sign = (r & 1) ? -1.f : 1.f;
    for (unsigned g = 0; g < count; g++)
      for (unsigned m = 0; m < CAL_MICS; m++) {
        out[g * 8 + 2 * m] += sign * iq[g * 8 + m];
        out[g * 8 + 2 * m + 1] += sign * iq[g * 8 + m + 4];
      }
    for (unsigned i = 0; i < CHANNELS; i++)
      f->ch[i].phase ^= 128;
    vTaskDelay(pdMS_TO_TICKS(quiet_ms));
  }
  for (unsigned k = 0; k < count * 8u; k++)
    out[k] *= (0.5f / pairs) * ((float)probe_hz / NOMINAL_HZ); // counts per nominal PDM window
  return 0;
}

static int cal_echo_single(uint8_t channel, uint16_t start, uint8_t width, uint8_t count,
                           uint16_t quiet_ms, float *out)
{
  field_t f = {0};
  f.ch[channel].level = CAL_ECHO_LEVEL;
  return differential(&f, start, width, count, quiet_ms, out, CAL_ECHO_REPEATS);
}

/* Stage A: table distance from the echo onset of a few ring channels. */
static int cal_echo_table(float c_mm_us, float *v_out, us_cal_progress_cb_t progress, void *context)
{
  float *prof = arena.solver.scratch.profile; /* 64 gates x 8 floats = 2 KB */
  float v_list[CAL_ECHO_A_CHANNELS * CAL_MICS];
  uint16_t nv = 0u;
  uint8_t i, m, used = 0u;
  for (i = 0u; i < CAL_CHANNELS && used < CAL_ECHO_A_CHANNELS; ++i) {
    float px = (float)cal_profile->coordinates[i].x_um * 0.001f;
    float py = (float)cal_profile->coordinates[i].y_um * 0.001f;
    float r = umh_sqrtf(px * px + py * py);
    if (r < 25.0f || r > 35.0f)
      continue;
    ++used;
    if (cal_echo_single(i, CAL_ECHO_A_START, 1u, CAL_ECHO_A_GATES, 10u, prof) != 0)
      return -1;
    for (m = 0u; m < CAL_MICS; ++m) {
      float peak, g, t, re, h = cal_hdist_mm(m, i);
      if (cal_direct_path_mm(m, i) < 25.0f)
        continue;
      g = cal_echo_onset(prof, m, &peak);
      if (g < 0.0f || peak < 4.0f)
        continue;
      t = ((float)CAL_ECHO_A_START + g) * period_us;
      re = (t - CAL_ECHO_ONSET_LAT_US) * c_mm_us;
      if (re <= h)
        continue;
      v_list[nv++] = 0.5f * (umh_sqrtf(re * re - h * h) - CAL_SRC_Z_MM);
    }
    cal_report(progress, context, US_CAL_MEASURE, (uint8_t)(2u + used));
  }
  if (nv < 4u)
    return -2;
  *v_out = cal_sort_median(v_list, nv);
  return 0;
}

static int cal_echo_make_plan(float v_mm, float c_mm_us, cal_echo_plan_t *plan)
{
  float second, end;
  int32_t start;
  uint8_t g, nb = 0u, ne = 0u;
  plan->v_mm = v_mm;
  plan->t_on_us = cal_echo_path_mm(30.0f, v_mm) / c_mm_us + CAL_ECHO_ONSET_LAT_US;
  start = (int32_t)lroundf(plan->t_on_us / period_us) - (int32_t)CAL_ECHO_B_PRE;
  if (start < 6)
    start = 6;
  plan->start = (uint16_t)start;
  second = 2.0f * (2.0f * v_mm + CAL_SRC_Z_MM) / c_mm_us;
  // Wait at least three double echoes or 5 ms, plus one tick for rounding.
  plan->quiet_ms = 1u + (uint16_t)fmaxf(5.f, ceilf(second * .003f));
  end = plan->t_on_us + 400.0f;
  if (plan->t_on_us + 0.8f * second < end)
    end = plan->t_on_us + 0.8f * second;
  plan->base_mask = 0u;
  plan->echo_mask = 0u;
  for (g = 0u; g < CAL_ECHO_B_GATES; ++g) {
    float t0 = (float)(plan->start + (uint16_t)g * CAL_ECHO_B_WIDTH) * period_us;
    float t1 = t0 + (float)CAL_ECHO_B_WIDTH * period_us;
    if (t0 >= plan->t_on_us - 300.0f && t1 <= plan->t_on_us - 50.0f) {
      plan->base_mask |= (uint16_t)(1u << g);
      ++nb;
    }
    if (t0 >= plan->t_on_us + 100.0f && t1 <= end) {
      plan->echo_mask |= (uint16_t)(1u << g);
      ++ne;
    }
  }
  return (nb >= 2u && ne >= 3u) ? 0 : -1;
}

/* echo - baseline for every microphone from a B-plan gate capture. */
static void cal_echo_reduce(const cal_echo_plan_t *plan, const float *gates, float d_re[CAL_MICS],
                            float d_im[CAL_MICS], float b_mag[CAL_MICS], float e_mag[CAL_MICS])
{
  uint8_t g, m;
  for (m = 0u; m < CAL_MICS; ++m) {
    float br = 0.0f, bi = 0.0f, er = 0.0f, ei = 0.0f;
    float nb = 0.0f, ne = 0.0f;
    for (g = 0u; g < CAL_ECHO_B_GATES; ++g) {
      float gr = gates[(uint32_t)g * 8u + m * 2u];
      float gi = gates[(uint32_t)g * 8u + m * 2u + 1u];
      if ((plan->base_mask >> g) & 1u) {
        br += gr;
        bi += gi;
        nb += 1.0f;
      }
      if ((plan->echo_mask >> g) & 1u) {
        er += gr;
        ei += gi;
        ne += 1.0f;
      }
    }
    br /= nb;
    bi /= nb;
    er /= ne;
    ei /= ne;
    d_re[m] = er - br;
    d_im[m] = ei - bi;
    if (b_mag != NULL)
      b_mag[m] = umh_sqrtf(br * br + bi * bi);
    if (e_mag != NULL)
      e_mag[m] = umh_sqrtf(er * er + ei * ei);
  }
}

/* Solve a 4x4 system in place (Gauss-Jordan, partial pivot). */
static int cal_solve4(float a[4][4], float b[4])
{
  uint8_t c, r, k;
  for (c = 0u; c < 4u; ++c) {
    uint8_t p = c;
    for (r = (uint8_t)(c + 1u); r < 4u; ++r)
      if (fabsf(a[r][c]) > fabsf(a[p][c]))
        p = r;
    if (fabsf(a[p][c]) < 1.0e-9f)
      return -1;
    if (p != c) {
      for (k = 0u; k < 4u; ++k) {
        float t = a[c][k];
        a[c][k] = a[p][k];
        a[p][k] = t;
      }
      {
        float t = b[c];
        b[c] = b[p];
        b[p] = t;
      }
    }
    for (r = 0u; r < 4u; ++r) {
      float f;
      if (r == c)
        continue;
      f = a[r][c] / a[c][c];
      for (k = c; k < 4u; ++k)
        a[r][k] -= f * a[c][k];
      b[r] -= f * b[c];
    }
  }
  for (c = 0u; c < 4u; ++c)
    b[c] /= a[c][c];
  return 0;
}

/* Stage E: measured focus |echo| at one microphone image. */
static int cal_echo_focus(const cal_echo_plan_t *plan, const uint8_t *phase_bytes,
                          const uint8_t *chans, uint8_t mic, float *mag_out)
{
  source_t point = {0};
  trims_t trim = {0};
  field_t frame;
  float d_re[CAL_MICS], d_im[CAL_MICS];
  uint8_t i;
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    trim.ch[i].phase = (phase_bytes != NULL) ? phase_bytes[i] : 0u;
    trim.ch[i].gain = 255u;
    trim.ch[i].enabled = 1u;
  }
  renderer_init(&arena.solver.renderer, &trim);
  point.p.x_um = (int32_t)lroundf(cal_mic_x_mm[mic] * 1000.0f);
  point.p.y_um = (int32_t)lroundf(cal_mic_y_mm[mic] * 1000.0f);
  point.p.z_um = (int32_t)lroundf((2.0f * plan->v_mm + 2.0f * CAL_SRC_Z_MM) * 1000.0f);
  point.amp = 128u;
  point.phase = 0u;

  memset(&frame, 0, sizeof(frame));
  if (!render(&arena.solver.renderer, &point, 1, &frame))
    return -1;
  for (i = 0u; i < CAL_CHANNELS; ++i)
    frame.ch[i].level = 0;
  for (i = 0u; i < CAL_ECHO_VERIFY_CHANNELS; ++i)
    frame.ch[chans[i]].level = CAL_ECHO_VERIFY_LEVEL;
  if (differential(&frame, plan->start, CAL_ECHO_B_WIDTH, CAL_ECHO_B_GATES, plan->quiet_ms,
                   arena.solver.gates, CAL_ECHO_REPEATS) != 0)
    return -2;
  cal_echo_reduce(plan, arena.solver.gates, d_re, d_im, NULL, NULL);
  *mag_out = umh_sqrtf(d_re[mic] * d_re[mic] + d_im[mic] * d_im[mic]);
  return 0;
}

// Publish the terminal state only after the quality, receiver mask and
// measurements have been copied into CAL_STATUS by us_calibration_run.
static int cal_echo_fail(umh_calibration_result_t *result, uint8_t flags, int rc)
{
  result->quality_flags |= flags;
  return rc;
}

static int cal_echo_run(const umh_device_profile_t *profile, us_cal_progress_cb_t progress,
                        void *context, umh_calibration_result_t *result)
{
  cal_echo_plan_t plan;
  float c_mm_s, c_mm_us, v_mm = 0.0f, sd2, err_sum = 0.0f, echo_med;
  float mic_med[CAL_MICS];
  float ph[CAL_CHANNELS];
  uint16_t pairs = 0u, covered = 0u, n_sort;
  uint8_t i, m, it, good_mics = 0u, dead = 0u;

  if (profile == NULL || result == NULL)
    return -1;
  memset(result, 0, sizeof(*result));
  cal_profile = profile;
  c_mm_s = sound_speed_um_per_s * 1.0e-3f;
  c_mm_us = c_mm_s * 1.0e-6f;
  probe_frequency(carrier_hz);
  cal_k_wave_mm = UMH_TWO_PI * carrier_hz / c_mm_s;

  cal_report(progress, context, US_CAL_MEASURE, 1u);
  /* ---- A: reflector distance ------------------------------------------ */
  {
    int rc = cal_echo_table(c_mm_us, &v_mm, progress, context);
    if (rc == -1)
      return cal_echo_fail(result, CAL_Q_MEASURE, -2);
    result->table_mm = v_mm;
    if (rc != 0 || v_mm < CAL_ECHO_V_MIN_MM || v_mm > CAL_ECHO_V_MAX_MM)
      return cal_echo_fail(result, CAL_Q_GEOM, -3);
  }
  if (cal_echo_make_plan(v_mm, c_mm_us, &plan) != 0)
    return cal_echo_fail(result, CAL_Q_GEOM, -3);

  /* ---- B: per-channel echo phasor ---------------------------------------- */
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    float d_re[CAL_MICS], d_im[CAL_MICS], b_mag[CAL_MICS], e_mag[CAL_MICS];
    if (cal_echo_single(i, plan.start, CAL_ECHO_B_WIDTH, CAL_ECHO_B_GATES, plan.quiet_ms,
                        arena.solver.gates) != 0)
      return cal_echo_fail(result, CAL_Q_MEASURE, -2);
    cal_echo_reduce(&plan, arena.solver.gates, d_re, d_im, b_mag, e_mag);
    for (m = 0u; m < CAL_MICS; ++m) {
      arena.solver.re[m][i] = d_re[m];
      arena.solver.im[m][i] = d_im[m];
      // A quiet microphone can pass a ratio test by chance. Never normalize
      // its noise into a unit phasor with the same weight as a real echo.
      float power = d_re[m] * d_re[m] + d_im[m] * d_im[m];
      cal_pair_mark(m, i, b_mag[m] < CAL_ECHO_BASE_RATIO * e_mag[m] &&
                          power >= CAL_ECHO_MIN_MAG * CAL_ECHO_MIN_MAG);
    }
    if ((i & 3u) == 0u)
      cal_report(progress, context, US_CAL_MEASURE,
                 (uint8_t)(10u + (uint32_t)i * 70u / CAL_CHANNELS));
  }
  cal_report(progress, context, US_CAL_SOLVE, 80u);

  /* ---- C: channel health ----------------------------------------------- */
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    float mx = 0.0f;
    for (m = 0u; m < CAL_MICS; ++m) {
      float a = umh_sqrtf(arena.solver.re[m][i] * arena.solver.re[m][i] +
                          arena.solver.im[m][i] * arena.solver.im[m][i]);
      if (a > mx)
        mx = a;
    }
    arena.solver.sort[i] = mx;
    ph[i] = mx;
  }
  echo_med = cal_sort_median(arena.solver.sort, CAL_CHANNELS);
  if (echo_med < CAL_ECHO_MIN_MAG)
    return cal_echo_fail(result, CAL_Q_COUPLING, -4);
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    cal_echo_dead[i] = (ph[i] < CAL_ECHO_DEAD_FRACTION * echo_med) ? 1u : 0u;
    if (cal_echo_dead[i] != 0u)
      ++dead;
  }
  result->dead_count = dead;

  /* ---- C: qualify receivers before normalising any phasors. */
  result->receivers = 0x80u;
  for (m = 0u; m < CAL_MICS; ++m) {
    uint8_t mic_pairs = 0;
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      bool valid = cal_hdist_mm(m, i) < CAL_ECHO_CONE_H_MM && !cal_echo_dead[i] &&
                   cal_pair_valid(m, i) && cal_direct_path_mm(m, i) > CAL_ECHO_MIN_RD_MM;
      cal_pair_mark(m, i, valid);
      mic_pairs += valid;
    }
    if (mic_pairs < CAL_ECHO_PASS_MIC_PAIRS) {
      for (i = 0u; i < CAL_CHANNELS; ++i)
        cal_pair_mark(m, i, 0u);
      continue;
    }
    ++good_mics;
    result->receivers |= 1u << m;
  }
  if (good_mics < 2u)
    return cal_echo_fail(result, CAL_Q_MICS, -5);

  // With two receivers only the shared emitters constrain relative phase.
  // Reject marginal pairs; a large union alone cannot validate the fit.
  bool dual = good_mics == 2u;
  for (m = 0u; m < CAL_MICS; ++m) {
    if (!(result->receivers & (1u << m)))
      continue;
    float *cr = arena.solver.scratch.rotated.d_re[m];
    float *sr = arena.solver.scratch.rotated.d_im[m];
    for (i = 0u; i < CAL_CHANNELS; ++i)
      cr[i] = cal_k_wave_mm * cal_echo_path_mm(cal_hdist_mm(m, i), v_mm);
    if (umh_cordic_sincos_batch(cr, sr, cr, CAL_CHANNELS))
      return cal_echo_fail(result, CAL_Q_FIT, -9);
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      if (!cal_pair_valid(m, i))
        continue;
      float zr = arena.solver.re[m][i], zi = arena.solver.im[m][i];
      if (dual && zr * zr + zi * zi < CAL_DUAL_MIN_MAG * CAL_DUAL_MIN_MAG) {
        cal_pair_mark(m, i, false);
        continue;
      }
      ++pairs;
      float c = cr[i], s = sr[i];
      float ur = zr * c + zi * s; /* z * exp(-j k r_e) */
      float ui = zi * c - zr * s;
      cal_normalize_phasor(&ur, &ui);
      cr[i] = ur;
      sr[i] = ui;
    }
  }
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    uint8_t n = 0u;
    for (m = 0u; m < CAL_MICS; ++m)
      n = (uint8_t)(n + cal_pair_valid(m, i));
    cal_echo_n[i] = n;
    if (n != 0u)
      ++covered;
    arena.solver.a_re[i] = 1.0f;
    arena.solver.a_im[i] = 0.0f;
  }
  if (dual && (covered + dead != CAL_CHANNELS || pairs < covered + CAL_DUAL_MIN_SHARED))
    return cal_echo_fail(result, CAL_Q_COUPLING, -4);

  /* u_mi = rho_m * a_i  (rho normalised, a = unnormalised phasor sum). */
  for (it = 0u; it < CAL_ECHO_ITERS; ++it) {
    for (m = 0u; m < CAL_MICS; ++m) {
      float sr = 0.0f, si = 0.0f;
      for (i = 0u; i < CAL_CHANNELS; ++i) {
        float ur, ui;
        if (cal_pair_valid(m, i) == 0u)
          continue;
        ur = arena.solver.scratch.rotated.d_re[m][i];
        ui = arena.solver.scratch.rotated.d_im[m][i];
        sr += ur * arena.solver.a_re[i] + ui * arena.solver.a_im[i];
        si += ui * arena.solver.a_re[i] - ur * arena.solver.a_im[i];
      }
      cal_normalize_phasor(&sr, &si);
      cal_rho_re[m] = sr;
      cal_rho_im[m] = si;
    }
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      float sr = 0.0f, si = 0.0f;
      for (m = 0u; m < CAL_MICS; ++m) {
        float ur, ui;
        if (cal_pair_valid(m, i) == 0u)
          continue;
        ur = arena.solver.scratch.rotated.d_re[m][i];
        ui = arena.solver.scratch.rotated.d_im[m][i];
        sr += ur * cal_rho_re[m] + ui * cal_rho_im[m];
        si += ui * cal_rho_re[m] - ur * cal_rho_im[m];
      }
      arena.solver.a_re[i] = sr;
      arena.solver.a_im[i] = si;
    }
  }
  if (umh_cordic_phase_batch(arena.solver.a_re, arena.solver.a_im, ph, CAL_CHANNELS) != 0) {
    return cal_echo_fail(result, CAL_Q_FIT, -9);
  }
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    if (cal_echo_n[i] == 0u)
      ph[i] = 0.0f;
  }
  /* Pair residual against the fit itself (before the gauge). */
  for (m = 0u; m < CAL_MICS; ++m) {
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      float ur, ui, vr, vi, wr, wi, ar, ai, e;
      if (cal_pair_valid(m, i) == 0u)
        continue;
      ur = arena.solver.scratch.rotated.d_re[m][i];
      ui = arena.solver.scratch.rotated.d_im[m][i];
      vr = ur * cal_rho_re[m] + ui * cal_rho_im[m];
      vi = ui * cal_rho_re[m] - ur * cal_rho_im[m];
      ar = arena.solver.a_re[i];
      ai = arena.solver.a_im[i];
      wr = vr * ar + vi * ai;
      wi = vi * ar - vr * ai;
      if (umh_cordic_phase_batch(&wr, &wi, &e, 1))
        return cal_echo_fail(result, CAL_Q_FIT, -9);
      err_sum += e * e;
    }
  }
  {
    // The global phase is shared by the channel and microphone fits.
    int32_t dof = (int32_t)pairs - (int32_t)covered - good_mics + 1;
    if (dof < 1)
      dof = 1;
    sd2 = err_sum / (float)dof;
  }

  /* Gauge: common + plane + x^2+y^2, gross faults excluded from the fit. */
  for (it = 0u; it < 3u; ++it) {
    float a[4][4], b[4];
    uint8_t r, c;
    memset(a, 0, sizeof(a));
    memset(b, 0, sizeof(b));
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      float x, y, g[4], w;
      if (cal_echo_n[i] == 0u || fabsf(ph[i]) >= 0.5f * UMH_PI)
        continue;
      x = (float)profile->coordinates[i].x_um * 2.0e-5f; /* / 50 mm */
      y = (float)profile->coordinates[i].y_um * 2.0e-5f;
      g[0] = 1.0f;
      g[1] = x;
      g[2] = y;
      g[3] = x * x + y * y;
      w = (float)cal_echo_n[i];
      for (r = 0u; r < 4u; ++r) {
        b[r] += w * g[r] * ph[i];
        for (c = 0u; c < 4u; ++c)
          a[r][c] += w * g[r] * g[c];
      }
    }
    if (cal_solve4(a, b) != 0)
      break;
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      float x, y;
      if (cal_echo_n[i] == 0u)
        continue;
      x = (float)profile->coordinates[i].x_um * 2.0e-5f;
      y = (float)profile->coordinates[i].y_um * 2.0e-5f;
      ph[i] = cal_wrap_pi(ph[i] - (b[0] + b[1] * x + b[2] * y + b[3] * (x * x + y * y)));
    }
  }

  /* Wiener shrinkage and byte quantisation. */
  {
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      float q = 0.0f;
      int32_t code;
      if (cal_echo_n[i] != 0u) {
        float p2 = ph[i] * ph[i];
        float shrink = 1.0f - sd2 / (float)cal_echo_n[i] / ((p2 > 1.0e-9f) ? p2 : 1.0e-9f);
        if (shrink < 0.0f)
          shrink = 0.0f;
        if (shrink > 1.0f)
          shrink = 1.0f;
        q = -shrink * ph[i];
      }
      code = (int32_t)lroundf(q * (256.0f / UMH_TWO_PI));
      code %= 256;
      if (code < 0)
        code += 256;
      result->phase_byte[i] = (uint8_t)code;
    }
    result->rms_after_deg = cal_deg(umh_sqrtf(sd2));
  }

  /* Relative amplitude |d| * r_e, normalised per microphone then per array. */
  for (m = 0u; m < CAL_MICS; ++m) {
    n_sort = 0u;
    for (i = 0u; i < CAL_CHANNELS; ++i) {
      if (cal_pair_valid(m, i) == 0u)
        continue;
      arena.solver.sort[n_sort++] = umh_sqrtf(arena.solver.re[m][i] * arena.solver.re[m][i] +
                                              arena.solver.im[m][i] * arena.solver.im[m][i]) *
                                    cal_echo_path_mm(cal_hdist_mm(m, i), v_mm);
    }
    mic_med[m] = cal_sort_median(arena.solver.sort, n_sort);
  }
  for (i = 0u; i < CAL_CHANNELS; ++i) {
    float v[CAL_MICS];
    uint16_t k = 0u;
    for (m = 0u; m < CAL_MICS; ++m) {
      if (cal_pair_valid(m, i) == 0u || mic_med[m] <= 0.0f)
        continue;
      v[k++] = umh_sqrtf(arena.solver.re[m][i] * arena.solver.re[m][i] +
                         arena.solver.im[m][i] * arena.solver.im[m][i]) *
               cal_echo_path_mm(cal_hdist_mm(m, i), v_mm) / mic_med[m];
    }
    ph[i] = (k != 0u) ? cal_sort_median(v, k) : 0.0f;
  }
  n_sort = 0u;
  for (i = 0u; i < CAL_CHANNELS; ++i)
    if (cal_echo_n[i] != 0u)
      arena.solver.sort[n_sort++] = ph[i];
  {
    float med = cal_sort_median(arena.solver.sort, n_sort);
    if (med <= 0.0f)
      med = 1.0f;

    for (i = 0u; i < CAL_CHANNELS; ++i) {
      float a = (cal_echo_dead[i] != 0u) ? 0.0f : ph[i] / med * 128.0f;
      if (a > 255.0f)
        a = 255.0f;
      result->amplitude[i] = (uint8_t)lroundf(a);
    }
  }

  /* ---- Quality gates ---------------------------------------------------- */
  if (covered < CAL_ECHO_PASS_COVERED)
    result->quality_flags |= CAL_Q_COUPLING;
  if (result->rms_after_deg > (dual ? CAL_DUAL_MAX_SD_DEG : CAL_ECHO_PASS_SD_DEG))
    result->quality_flags |= CAL_Q_FIT;
  if (dead > CAL_ECHO_PASS_DEAD)
    result->quality_flags |= CAL_Q_LEVEL;
  if (result->quality_flags != 0u)
    return cal_echo_fail(result, 0u, -6);

  /* ---- E: real focus test, candidate vs zero correction ----------------- */
  cal_report(progress, context, US_CAL_VERIFY, 86u);
  {
    uint64_t seed = 0x5DEECE66Dull;
    float sum_db = 0.0f;
    uint8_t sets = 0u, s;
    for (m = 0u; m < CAL_MICS; ++m) {
      uint8_t pool[CAL_CHANNELS], np = 0u;
      for (i = 0u; i < CAL_CHANNELS; ++i)
        if (cal_pair_valid(m, i) != 0u)
          pool[np++] = i;
      if (np < CAL_ECHO_VERIFY_CHANNELS)
        continue;
      float mic_db = 0.f;
      uint8_t mic_sets = 0u;
      for (s = 0u; s < CAL_ECHO_VERIFY_SETS; ++s) {
        uint8_t ch[CAL_ECHO_VERIFY_CHANNELS], k = 0u, j;
        float mag_c, mag_0;
        while (k < CAL_ECHO_VERIFY_CHANNELS) {
          uint8_t pick = pool[cal_mix32(&seed) % np], dup = 0u;
          for (j = 0u; j < k; ++j)
            if (ch[j] == pick)
              dup = 1u;
          if (dup == 0u)
            ch[k++] = pick;
        }
        if (cal_echo_focus(&plan, result->phase_byte, ch, m, &mag_c) != 0 ||
            cal_echo_focus(&plan, NULL, ch, m, &mag_0) != 0)
          return cal_echo_fail(result, CAL_Q_MEASURE, -7);
        // Two noise-floor samples are not a successful 0 dB verification.
        if (fmaxf(mag_c, mag_0) < CAL_ECHO_MIN_MAG)
          continue;
        mic_db += 20.f * log10f(fmaxf(mag_c, CAL_ECHO_MIN_MAG) / fmaxf(mag_0, CAL_ECHO_MIN_MAG));
        ++mic_sets;
      }
      // Neither receiver may hide a missing or degraded focus on the other.
      if (dual && (mic_sets < CAL_ECHO_VERIFY_SETS - 1u || mic_db <= 0.f))
        result->quality_flags |= CAL_Q_VERIFY;
      sum_db += mic_db;
      sets += mic_sets;
      cal_report(progress, context, US_CAL_VERIFY, (uint8_t)(86u + 3u * (m + 1u)));
    }
    result->verify_gain_db = (sets != 0u) ? sum_db / (float)sets : 0.0f;
    if (result->quality_flags || sets < good_mics * CAL_ECHO_VERIFY_SETS / 2 ||
        result->verify_gain_db < CAL_ECHO_VERIFY_MIN_DB)
      return cal_echo_fail(result, CAL_Q_VERIFY, -8);
  }

  return 0;
}
static void report(uint8_t state, uint8_t progress, void *ctx)
{
  cal_status_t *s = ctx;
  s->state = state;
  s->progress = progress;
}
void us_calibration_run(profile_t *p, cal_status_t *status)
{
  umh_calibration_result_t result;
  memset(cal_echo_dead, 0, sizeof cal_echo_dead);
  int rc = cal_echo_run(&device, report, status, &result);
  trims_t t = p->trim;
  status->quality = result.quality_flags;
  status->receivers = result.receivers;
  status->dead = result.dead_count;
  status->distance_mm = result.table_mm;
  status->rms_deg = result.rms_after_deg;
  status->gain_db = result.verify_gain_db;
  for (unsigned i = 0; i < CHANNELS; i++) {
    bool bad = cal_echo_dead[i];
    if (bad)
      status->bad[i / 8] |= 1u << (i % 8);
    status->amplitude[i] = result.amplitude[i];
    t.ch[i].phase = result.phase_byte[i];
    t.ch[i].enabled = !bad;
  }
  uint8_t state = US_CAL_FAIL;
  if (rc || cancelled())
    fault(FAULT_CAL);
  else if (!profile_commit(p, &t))
    fault(FAULT_NV);
  else
    state = US_CAL_OK;
  status->progress = 100;
  status->state = state;
}

// Keep physical time windows fixed while the sample period varies. Give
// boundary gates proportional weight: adding a whole gate at once can
// create false peaks on the rising edge of a narrow-band transducer.
static void sweep_window(const cal_echo_plan_t *plan, float begin, float end, float *out)
{
  const float span = CAL_ECHO_B_WIDTH * period_us;
  float total = 0;
  memset(out, 0, 8 * sizeof(float));
  for (unsigned g = 0; g < CAL_ECHO_B_GATES; g++) {
    float t = plan->start * period_us + g * span - plan->t_on_us;
    float w = fminf(end, t + span) - fmaxf(begin, t);
    if (w <= 0)
      continue;
    total += w;
    for (unsigned j = 0; j < 8; j++)
      out[j] += w * arena.solver.gates[8 * g + j];
  }
  for (unsigned j = 0; j < 8; j++)
    out[j] /= total;
}

// Probe each active TX separately, so a change of wavelength cannot steer
// a combined beam past a microphone or bias the result via stale trims.
// Integrate echo power (not phase) over the same aperture at every point.
static bool resonance_point(const trims_t *trim, resonance_t *s, uint32_t hz, unsigned *coverage)
{
  cal_echo_plan_t plan;
  probe_frequency(hz);
  if (cal_echo_make_plan(s->distance_mm, sound_speed_um_per_s * 1e-9f, &plan))
    return false;
  unsigned good[CAL_MICS] = {0}, n = 0;
  float power = 0;
  *coverage = 0;
  for (unsigned i = 0; i < CHANNELS; ++i) {
    if (!trim->ch[i].enabled)
      continue;
    field_t f = {0};
    f.ch[i].level = 8; // keep the centre RX linear across the sweep
    if (cancelled() || differential(&f, plan.start, CAL_ECHO_B_WIDTH, CAL_ECHO_B_GATES,
                                    plan.quiet_ms, arena.solver.gates, 1))
      return false;
    float base[8], echo[8];
    sweep_window(&plan, -280.f, -70.f, base);
    sweep_window(&plan, 160.f, 380.f, echo);
    bool covered = false;
    for (unsigned m = 0; m < CAL_MICS; ++m) {
      unsigned j = 2 * m;
      float x = echo[j] - base[j], y = echo[j + 1] - base[j + 1];
      float p = x * x + y * y;
      float b = base[j] * base[j] + base[j + 1] * base[j + 1];
      float e = echo[j] * echo[j] + echo[j + 1] * echo[j + 1];
      power += p;
      if (b < CAL_ECHO_BASE_RATIO * CAL_ECHO_BASE_RATIO * e && p >= 36.f) {
        good[m]++;
        covered = true;
      }
    }
    *coverage += covered;
    ++n;
  }
  s->receivers = 0;
  for (unsigned m = 0; m < CAL_MICS; ++m)
    if (good[m] >= CAL_ECHO_PASS_MIC_PAIRS)
      s->receivers |= 1u << m;
  s->score = n ? umh_sqrtf(power / n) : 0.f;
  s->test_hz = hz;
  if (hz == NOMINAL_HZ)
    s->nominal = s->score;
  return !cancelled();
}

static bool reject_sweep(resonance_t *s, unsigned reason)
{
  s->quality = reason;
  fault(FAULT_CAL);
  return false;
}

bool resonance_run(profile_t *p, resonance_t *s, bool dry_run)
{
  cal_profile = &device;
  s->state = US_CAL_MEASURE;
  // The old carrier can itself be off resonance. Retry ranging on either
  // side before rejecting the geometry, never infer distance from silence.
  const uint32_t ranging[] = {carrier_hz, 38000, 42000};
  for (unsigned i = 0; i < 3; i++) {
    probe_frequency(ranging[i]);
    int rc = cal_echo_table(sound_speed_um_per_s * 1e-9f, &s->distance_mm, NULL, NULL);
    if (rc == -1 || cancelled())
      return reject_sweep(s, CAL_Q_MEASURE);
    if (!rc && s->distance_mm >= CAL_ECHO_V_MIN_MM && s->distance_mm <= CAL_ECHO_V_MAX_MM)
      break;
    if (i == 2)
      return reject_sweep(s, CAL_Q_GEOM);
  }
  float floor = 1e9f;
  unsigned coverage;
  for (uint32_t hz = MIN_HZ; hz <= MAX_HZ; hz += 250) {
    if (!resonance_point(&p->trim, s, hz, &coverage))
      return reject_sweep(s, CAL_Q_MEASURE);
    floor = fminf(floor, s->score);
    if (s->score > s->peak) {
      s->peak = s->score;
      s->best_hz = hz;
    }
    s->progress = 2 + (hz - MIN_HZ) * 48 / (MAX_HZ - MIN_HZ);
  }
  if (s->peak < 9.f || s->peak < 1.15f * floor)
    return reject_sweep(s, CAL_Q_LEVEL);
  if (s->best_hz <= MIN_HZ || s->best_hz >= MAX_HZ)
    return reject_sweep(s, CAL_Q_FIT);

  // Reverse the scan to catch moving reflectors and temperature drift.
  // Select by mean power over both passes, not a single lucky peak.
  uint32_t lo = s->best_hz - 250, first = 0;
  float scores[21], best = 0;
  s->state = US_CAL_SOLVE;
  for (unsigned i = 0; i < 42; ++i) {
    unsigned j = i < 21 ? i : 41 - i;
    if (!resonance_point(&p->trim, s, lo + j * 25, &coverage))
      return reject_sweep(s, CAL_Q_MEASURE);
    if (i < 21) {
      scores[j] = s->score;
      if (scores[j] > scores[first])
        first = j;
    } else {
      float mean = .5f * (scores[j] * scores[j] + s->score * s->score);
      if (mean > best) {
        best = mean;
        s->best_hz = s->test_hz;
        s->peak = umh_sqrtf(mean);
      }
    }
    s->progress = 51 + i;
  }
  if (s->best_hz == lo || s->best_hz == lo + 500 ||
      fabsf((float)s->best_hz - (lo + first * 25)) > 150.f)
    return reject_sweep(s, CAL_Q_FIT);
  s->state = US_CAL_VERIFY;
  if (!resonance_point(&p->trim, s, NOMINAL_HZ, &coverage) ||
      !resonance_point(&p->trim, s, s->best_hz, &coverage))
    return reject_sweep(s, CAL_Q_MEASURE);
  s->progress = 98;
  if (!s->receivers || !(s->receivers & (s->receivers - 1)) || coverage < CAL_ECHO_PASS_COVERED)
    return reject_sweep(s, CAL_Q_MICS);
  if (s->score < 9.f || fabsf(s->score - s->peak) > .12f * s->peak || s->score < .98f * s->nominal)
    return reject_sweep(s, CAL_Q_VERIFY);
  if (cancelled())
    return reject_sweep(s, CAL_Q_MEASURE);
  if (!dry_run && p->hz != s->best_hz) {
    s->state = US_CAL_WRITE;
    profile_t next = *p;
    next.hz = s->best_hz;
    if (!profile_commit(&next, &next.trim)) {
      fault(FAULT_NV);
      s->quality = 8;
      return false;
    }
    *p = next;
  }
  return true;
}
