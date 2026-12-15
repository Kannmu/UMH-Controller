#include "fpga_link.h"
#include "spi.h"
#include <string.h>

static uint8_t tx[1036], rx[1036];
static uint16_t sequence;
static bool synced;
link_status_t link_status;

// DMA channels are configured once by SPI1 MSP. The owner retires both
// directions before deasserting CS. No interrupt touches these descriptors.
static bool exchange(uint8_t *dst, unsigned n)
{
  DMA_Channel_TypeDef *out = DMA1_Channel1, *in = DMA1_Channel2;
  uint32_t start = TIM2->CNT;
  DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
  in->CPAR = out->CPAR = (uint32_t)&SPI1->DR;
  in->CMAR = (uint32_t)dst;
  out->CMAR = (uint32_t)tx;
  in->CNDTR = out->CNDTR = n;
  SPI1->CR2 |= SPI_CR2_FRXTH | SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
  SPI1->CR1 |= SPI_CR1_SPE;
  FPGA_CS_GPIO_Port->BRR = FPGA_CS_Pin;
  __DMB();
  in->CCR |= DMA_CCR_EN;
  out->CCR |= DMA_CCR_EN;
  bool ok = true;
  while (in->CNDTR || (SPI1->SR & SPI_SR_BSY)) {
    if ((DMA1->ISR & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2)) || TIM2->CNT - start > 400) {
      ok = false;
      break;
    }
  }
  out->CCR &= ~DMA_CCR_EN;
  in->CCR &= ~DMA_CCR_EN;
  FPGA_CS_GPIO_Port->BSRR = FPGA_CS_Pin;
  __DMB();
  if (!ok) {
    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();
    MX_SPI1_Init();
  }
  return ok;
}

static bool exchange_frame(uint8_t op, uint8_t flags, unsigned bytes, uint8_t *destination)
{
  uint8_t *p = destination ? destination : rx;
  unsigned n = bytes + 4;
  if (n > sizeof tx)
    return false;
  if (n < 12)
    n = 12;
  if (op == MOD_FEED)
    flags = bytes;
  tx[0] = op;
  tx[1] = flags;
  uint16_t prev = sequence++;
  memcpy(tx + 2, &sequence, 2);

  if (n > 4 + bytes)
    memset(tx + 4 + bytes, 0, n - 4 - bytes);
  if (!exchange(p, n) || p[0] != 8) {
    synced = false;
    return false;
  }
  // TX_STOP also starts a new link session after watchdog expiry. In
  // that case the old command sequence has already been discarded.
  bool confirmed = !(p[3] & 8) && (p[5] | (p[6] << 8)) == prev;
  bool ok = (p[3] & 0x10) ? op == TX_STOP : !synced || confirmed;
  synced = true;
  link_status.flags = p[1];
  link_status.fill = p[2] | ((p[3] & 7) << 8);
  link_status.ready = p[4];
  memcpy(&link_status.time_us, p + 7, 4);
  return ok;
}

bool transact(uint8_t op, uint8_t flags, const void *src, unsigned bytes, uint8_t *destination)
{
  if (bytes > sizeof tx - 4 || (bytes && !src) || (op == MOD_FEED && bytes > 255))
    return false;
  if (bytes)
    memcpy(tx + 4, src, bytes);
  return exchange_frame(op, flags, bytes, destination);
}

bool credit(void)
{
  uint32_t start = TIM2->CNT;
  do {
    if (!transact(SPI_STATUS, 0, NULL, 0, NULL))
      return false;
    if (link_status.flags & CREDIT)
      return true;
  } while (TIM2->CNT - start < 120);
  return false;
}

bool sense_start(const sense_t *cfg)
{
  if (!cfg)
    return transact(MIC_CTRL, 0, NULL, 0, NULL);
  sense_t hw = *cfg;
  hw.step -= hw.width;
  return transact(MIC_CTRL, 1 | (cfg->flags << 1), &hw, 6, NULL);
}

bool sense_read(unsigned base, unsigned count, unsigned stride, uint8_t *destination)
{
  uint8_t *p = destination ? destination : rx;
  unsigned size = 12 + count * stride;
  if (size > sizeof tx)
    return false;
  memset(tx + 4, 0, size - 4);
  tx[4] = count;
  // Provide dummy clocks after the request without copying the response.
  return exchange_frame(READ_MIC, base, size - 4, p);
}
