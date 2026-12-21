#include "eeprom_profile.h"
#include "i2c_bus.h"
#include "at24c16.h"
#include <string.h>

#define LEGACY_MAGIC 0x38484D55u
#define MAGIC 0x52484D55u
#define COMMITTED 0xA55A38C3u
#define HALF 1024u
typedef struct {
  uint32_t magic;
  profile_t p;
  uint32_t crc, commit;
} record_t;
WIRE_SIZE(record_t, 276);
_Static_assert(sizeof(record_t) <= HALF, "AT24C16 copy");

void defaults(profile_t *p)
{
  *p = (profile_t){.trim.rgb_gain = {255, 255, 255}};
  for (unsigned i = 0; i < CHANNELS; i++)
    p->trim.ch[i] = (trim_t){0, 255, 1};
}

static bool valid(const record_t *r)
{
  return (!r->p.hz || (r->p.hz >= MIN_HZ && r->p.hz <= MAX_HZ)) &&
         r->magic == MAGIC && r->commit == COMMITTED && r->p.generation &&
         r->crc == profile_crc(r, offsetof(record_t, crc));
}

static bool scan(record_t *best, unsigned *target)
{
  record_t r;
  *best = (record_t){0};
  *target = 0;
  for (unsigned a = 0; a < 2 * HALF; a += HALF) {
    if (!at24_transfer(a, &r, sizeof r, false))
      return false;
    // Original 272 B v8 records end with CRC + marker where hz + crc
    // now live. Validate in place; do not touch EEPROM until a real commit.
    if (r.magic == LEGACY_MAGIC && r.crc == COMMITTED && r.p.generation &&
        r.p.hz == profile_crc(&r, offsetof(record_t, p.hz)))
      r.p.hz = 0;
    else if (!valid(&r))
      continue;
    if (r.p.generation > best->p.generation) {
      *best = r;
      *target = HALF - a;
    }
  }
  return true;
}

bool profile_load(profile_t *p)
{
  record_t r;
  unsigned target;
  if (!i2c_acquire(40))
    return false;
  bool ok = scan(&r, &target);
  i2c_release(!ok);
  if (!ok || !r.p.generation)
    return false;
  *p = r.p;
  return true;
}

bool profile_commit(profile_t *p, const trims_t *trim)
{
  record_t r, verify;
  unsigned a;
  if (!i2c_acquire(40))
    return false;
  bool ok = scan(&r, &a);
  if (ok && p->generation == r.p.generation && r.p.generation < UINT32_MAX &&
      (!p->hz || (p->hz >= MIN_HZ && p->hz <= MAX_HZ))) {
    r.magic = MAGIC;
    r.p.generation++;
    r.p.trim = *trim;
    r.p.hz = p->hz;
    r.commit = 0;
    r.crc = profile_crc(&r, offsetof(record_t, crc));
    unsigned marker = a + offsetof(record_t, commit);
    ok = at24_transfer(marker, &r.commit, 4, true) &&
         at24_transfer(a, &r, offsetof(record_t, commit), true) &&
         at24_transfer(a, &verify, sizeof verify, false) && !memcmp(&r, &verify, sizeof r);
    r.commit = COMMITTED;
    ok = ok && at24_transfer(marker, &r.commit, 4, true) &&
         at24_transfer(a, &verify, sizeof verify, false) && valid(&verify) &&
         !memcmp(&r, &verify, sizeof r);
    if (ok)
      *p = r.p;
  } else
    ok = false;
  i2c_release(!ok);
  return ok;
}
