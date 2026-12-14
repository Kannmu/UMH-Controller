#include "at24c16.h"
#include "crc.h"
#include "i2c.h"
#include "FreeRTOS.h"
#include "task.h"

uint32_t profile_crc(const void *p, uint32_t n)
{
  return umh_crc32(p, n);
}

bool at24_transfer(unsigned addr, void *buf, unsigned len, bool write)
{
  if (addr >= 2048 || len > 2048 - addr)
    return false;
  uint8_t *ptr = buf;
  while (len) {
    unsigned n = write ? 16 - (addr % 16) : 32 - (addr % 32);
    if (n > len)
      n = len;
    uint16_t dev = (0x50u | (addr >> 8)) << 1;
    if (write) {
      if (HAL_I2C_Mem_Write(&hi2c1, dev, addr & 255, I2C_MEMADD_SIZE_8BIT, ptr, n, 20) != HAL_OK)
        return false;
      vTaskDelay(pdMS_TO_TICKS(6)); // tWR <= 5 ms, allow one tick of quantization
    } else if (HAL_I2C_Mem_Read(&hi2c1, dev, addr & 255, I2C_MEMADD_SIZE_8BIT, ptr, n, 20) != HAL_OK)
      return false;
    len -= n;
    ptr += n;
    addr += n;
  }
  return true;
}
