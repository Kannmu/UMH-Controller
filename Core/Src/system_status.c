#include "system_status.h"
#include "main.h"
#include <string.h>

static volatile uint32_t time_wrap_count;
static uint8_t time_ready;
static volatile uint32_t sync_edge_tick;
static volatile uint8_t sync_edge_valid, sync_fresh;
uint32_t system_capture(void)
{
  sync_edge_tick = TIM2->CCR3;
  sync_edge_valid = 1u;
  sync_fresh = 1u;
  return sync_edge_tick;
}

void system_sync_set_monitor(uint8_t enabled)
{
  GPIO_InitTypeDef sync_input = {
    .Pin = SYNC_IN_Pin,
    .Mode = GPIO_MODE_AF_PP,
    .Pull = GPIO_PULLDOWN,
    .Alternate = GPIO_AF10_TIM2
  };
  TIM2->CCER = 0u;
  TIM2->SR = ~(TIM_SR_CC3IF | TIM_SR_CC3OF);
  sync_edge_tick = 0u;
  sync_edge_valid = sync_fresh = 0u;
  if (enabled != 0u) {
    HAL_GPIO_Init(SYNC_IN_GPIO_Port, &sync_input);
    TIM2->CCER = TIM_CCER_CC3E;
  }
}

void system_time_init(void)
{
  uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  if ((RCC->CFGR & RCC_CFGR_PPRE1_2) != 0u) timer_clock *= 2u;
  if (timer_clock < 1000000u) timer_clock = 1000000u;
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = TIM_CR1_URS;
  TIM2->PSC = (uint16_t)(timer_clock / 1000000u - 1u);
  TIM2->ARR = UINT32_MAX;
  TIM2->CNT = 0u;
  TIM2->DIER = 0u;
  TIM2->CCER = 0u;
  TIM2->CCMR2 = TIM_CCMR2_CC3S_0 | TIM_CCMR2_IC3F_1 | TIM_CCMR2_IC3F_0;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0u;
  system_sync_set_monitor(1u);
  TIM2->CR1 = TIM_CR1_CEN | TIM_CR1_URS;
  time_wrap_count = 0u;
  time_ready = 1u;
}

static uint64_t system_time_after_wrap(void)
{
  uint32_t primask = __get_PRIMASK();
  uint32_t count;
  uint32_t wraps;
  __disable_irq();
  wraps = time_wrap_count;
  count = TIM2->CNT;
  if ((TIM2->SR & TIM_SR_UIF) != 0u) {
    TIM2->SR = ~TIM_SR_UIF;
    time_wrap_count = ++wraps;
    count = TIM2->CNT;
  }
  __set_PRIMASK(primask);
  return ((uint64_t)wraps << 32) | count;
}

uint64_t system_time_us(void)
{
  if (time_ready == 0u) return (uint64_t)HAL_GetTick() * 1000u;
  uint32_t wraps = time_wrap_count;
  uint32_t count = TIM2->CNT;
  if ((TIM2->SR & TIM_SR_UIF) != 0u || wraps != time_wrap_count)
    return system_time_after_wrap();
  return ((uint64_t)wraps << 32) | count;
}

void system_sync_snapshot(umh_sync_status_t *snapshot)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t capture_status = TIM2->SR;
  uint32_t flags = sync_fresh ? UMH_SYNC_FRESH : 0u;
  sync_fresh = 0u;
  if (!(TIM2->DIER & TIM_DIER_CC3IE) && (capture_status & TIM_SR_CC3IF) != 0u) {
    sync_edge_tick = TIM2->CCR3;
    sync_edge_valid = 1u;
    flags |= UMH_SYNC_FRESH;
    capture_status |= TIM2->SR;
  }
  if ((capture_status & TIM_SR_CC3OF) != 0u) {
    TIM2->SR = ~TIM_SR_CC3OF;
    flags |= UMH_SYNC_OVERCAPTURE;
  }
  if (sync_edge_valid != 0u) flags |= UMH_SYNC_VALID;
  if ((SYNC_IN_GPIO_Port->IDR & SYNC_IN_Pin) != 0u) flags |= UMH_SYNC_INPUT_HIGH;
  snapshot->device_time_us = system_time_us();
  snapshot->edge_tick_us = sync_edge_tick;
  snapshot->flags = flags;
  __set_PRIMASK(primask);
}

void configureTimerForRunTimeStats(void) { }

/* Scheduler run-time accounting.
 *
 * TIM2 already runs as the 1 MHz wall clock, so the same free-running counter
 * gives the profiler microsecond resolution instead of the 1 ms tick.  The
 * kernel only ever subtracts two samples (ulTaskSwitchedInTime), so the 32-bit
 * wrap every 71 minutes costs exactly the one switch interval that straddles
 * it; no accumulated state depends on the absolute value.  Before
 * system_time_init() starts TIM2 the counter reads 0, which is also where the
 * timer starts, so the transition is continuous. */
unsigned long getRunTimeCounterValue(void)
{
  return time_ready != 0u ? (unsigned long)TIM2->CNT : 0ul;
}
