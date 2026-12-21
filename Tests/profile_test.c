#include "eeprom_profile.h"
#include "at24c16.h"
#include "i2c_bus.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t mem[2048], backup[2048];
static int budget;
static bool held;
bool i2c_acquire(uint32_t timeout)
{
  (void)timeout;
  assert(!held);
  return held = true;
}
void i2c_release(bool failed)
{
  (void)failed;
  assert(held);
  held = false;
}
bool at24_transfer(unsigned addr, void *buf, unsigned len, bool write)
{
  assert(held && addr + len <= sizeof mem);
  if (!write)
    memcpy(buf, mem + addr, len);
  else
    for (unsigned i = 0; i < len; i++) {
      if (!budget--)
        return false;
      mem[addr + i] = ((uint8_t *)buf)[i];
    }
  return true;
}
uint32_t profile_crc(const void *p, uint32_t n)
{
  uint32_t c = ~0u;
  for (unsigned i = 0; i < n; i++) {
    c ^= ((const uint8_t *)p)[i];
    for (unsigned b = 0; b < 8; b++)
      c = (c >> 1) ^ ((c & 1) ? 0xEDB88320u : 0u);
  }
  return ~c;
}
int main(void)
{
  profile_t p;
  assert(profile_crc("123456789", 9) == 0xCBF43926u);
  defaults(&p);
  assert(!profile_load(&p));
  uint32_t legacy[68] = {0x38484D55u, 42};
  legacy[66] = profile_crc(legacy, 264);
  legacy[67] = 0xA55A38C3u;
  memcpy(mem, legacy, sizeof legacy);
  assert(profile_load(&p) && p.generation == 42 && p.hz == 0);
  memset(mem, 0, sizeof mem);
  defaults(&p);
  p.hz = 38250;
  budget = 1000;
  assert(profile_commit(&p, &p.trim));
  p.trim.ch[0].phase = 55;
  assert(profile_commit(&p, &p.trim));
  assert(p.generation == 2);
  memcpy(backup, mem, sizeof mem);
  trims_t next = p.trim;
  next.ch[0].phase = 66;
  for (budget = 0; budget < 280;) {
    int cut = budget;
    memcpy(mem, backup, sizeof mem);
    assert(!profile_commit(&p, &next));
    assert(profile_load(&p) && p.generation == 2 && p.trim.ch[0].phase == 55 && p.hz == 38250);
    budget = cut + 1;
  }
  assert(profile_commit(&p, &next) && p.generation == 3);
  mem[24] ^= 1;
  assert(profile_load(&p) && p.generation == 2);
  puts("PASS CRC, both copies and all 280 interrupted commit boundaries");
}
