#include "fpga_link.h"
#include "spi.h"
#include <string.h>

#include "FreeRTOS.h"
#include "semphr.h"

enum { PREFIX = 12 };
static uint8_t tx[4 + sizeof(field_t) + sizeof(rgb_t)], rx[PREFIX], dummy, discard;
static StaticSemaphore_t dma_storage;
static SemaphoreHandle_t dma_done;
static uint16_t sequence;
static bool synced;
link_status_t link_status;

void link_init(void)
{
  dma_done = xSemaphoreCreateBinaryStatic(&dma_storage);
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}

void DMA1_Channel2_IRQHandler(void)
{
  BaseType_t wake = pdFALSE;
  DMA1_Channel2->CCR &= ~(DMA_CCR_TCIE | DMA_CCR_TEIE);
  xSemaphoreGiveFromISR(dma_done, &wake);
  portYIELD_FROM_ISR(wake);
}

// The 12-byte prefix takes 2.26 us. Keep CS asserted while switching to
// the payload. Only SRAM1 is visible to DMA. A separate semaphore keeps
// TIM7, PA9 and command notifications pending during a bulk transfer.
static bool transfer(uint8_t *src, uint8_t *dst, unsigned n, bool bulk)
{
  DMA_Channel_TypeDef *out = DMA1_Channel1, *in = DMA1_Channel2;
  DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
  in->CPAR = out->CPAR = (uint32_t)&SPI1->DR;
  in->CMAR = (uint32_t)dst;
  out->CMAR = (uint32_t)src;
  in->CNDTR = out->CNDTR = n;
  uint32_t config = DMA_CCR_PL | DMA_CCR_EN;
  __DMB();
  in->CCR =
      config | (dst == &discard ? 0 : DMA_CCR_MINC) | (bulk ? DMA_CCR_TCIE | DMA_CCR_TEIE : 0);
  out->CCR = config | DMA_CCR_DIR | (src == &dummy ? 0 : DMA_CCR_MINC);
  bool ok = !bulk || xSemaphoreTake(dma_done, 2) == pdTRUE;
  uint32_t start = TIM2->CNT;
  while (ok && ((!bulk && in->CNDTR) || (SPI1->SR & SPI_SR_BSY)))
    ok = TIM2->CNT - start < 20;
  in->CCR = out->CCR = 0;
  __DMB();
  return ok && !in->CNDTR && !out->CNDTR && !(DMA1->ISR & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2));
}
static bool exchange_frame(uint8_t op, uint8_t flags, unsigned bytes, uint8_t *destination)
{
  uint8_t *p = rx;
  if (op == MOD_FEED)
    flags = bytes;
  tx[0] = op;
  tx[1] = flags;
  uint16_t prev = sequence++;
  memcpy(tx + 2, &sequence, 2);
  if (bytes < 8)
    memset(tx + 4 + bytes, 0, 8 - bytes);
  SPI1->CR2 |= SPI_CR2_FRXTH | SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
  SPI1->CR1 |= SPI_CR1_SPE;
  FPGA_CS_GPIO_Port->BRR = FPGA_CS_Pin;
  bool ok = transfer(tx, rx, PREFIX, false);
  if (ok && bytes > 8)
    ok = transfer(destination ? &dummy : tx + PREFIX, destination ? destination : &discard,
                  bytes - 8, true);
  FPGA_CS_GPIO_Port->BSRR = FPGA_CS_Pin;
  if (!ok) {
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
    xSemaphoreTake(dma_done, 0);
    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();
    MX_SPI1_Init();
  }
  if (!ok || p[0] != 8) {
    synced = false;
    return false;
  }
  // TX_STOP also starts a new link session after watchdog expiry. In
  // that case the old command sequence has already been discarded.
  bool confirmed = !(p[3] & 8) && (p[5] | (p[6] << 8)) == prev;
  ok = (p[3] & 0x10) ? (op == TX_STOP && !flags) : !synced || confirmed;
  synced = true;
  link_status.flags = p[1];
  if (op == TX_STOP)
    link_status.fading = flags & 1;
  else if (p[1] & CREDIT)
    link_status.fading = false;
  link_status.fill = p[2] | ((p[3] & 7) << 8);
  // MIC_CTRL replaces the ring at CS rise. No word from the old
  // snapshot may be drained into the new session in this iteration.
  link_status.ready = op == MIC_CTRL ? 0 : p[4];
  if (op == MIC_CTRL)
    link_status.flags &= ~(DONE | OVERFLOW);
  link_status.prepared = (p[3] & 32) != 0;
  link_status.epoch++;
  if (op == READ_MIC)
    memcpy(&link_status.origin_us, p + 7, 4);
  return ok;
}

bool transact(uint8_t op, uint8_t flags, const void *src, unsigned bytes)
{
  if (bytes > sizeof tx - 4 || (bytes && !src))
    return false;
  if (bytes)
    memcpy(tx + 4, src, bytes);
  return exchange_frame(op, flags, bytes, NULL);
}

bool credit(void)
{
  uint32_t start = TIM2->CNT;
  do {
    if (!transact(SPI_STATUS, 0, NULL, 0))
      return false;
    if (link_status.flags & CREDIT)
      return true;
  } while (TIM2->CNT - start < 120);
  return false;
}

bool sense_start(const sense_t *cfg)
{
  if (!cfg)
    return transact(MIC_CTRL, 0, NULL, 0);
  sense_t hw = *cfg;
  hw.step -= hw.width;
  return transact(MIC_CTRL, 1 | (cfg->flags << 1), &hw, 6);
}

bool sense_read(unsigned base, unsigned count, unsigned stride, uint8_t *destination)
{
  unsigned n = count * stride;
  uintptr_t addr = (uintptr_t)destination;
  if (!count || count > 128 || (stride != 16 && stride != 8) || n > 1024 || addr < 0x20000000u ||
      addr > 0x20018000u - n)
    return false;
  memset(tx + 4, 0, 8);
  tx[4] = count;
  return exchange_frame(READ_MIC, base, 8 + n, destination);
}
