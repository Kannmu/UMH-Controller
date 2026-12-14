#include "carrier_sync.h"
#include "carrier_sync_tracker.h"
#include "main.h"
#include "system_status.h"

#define TIMER_INPUT_HZ 170000000u
#define TIMER_PSC (TIMER_INPUT_HZ / UMH_CARRIER_SYNC_TIMER_HZ - 1u)

static umh_carrier_tracker_t tracker;
static volatile uint8_t mode;
static uint8_t trim;

_Static_assert(TIMER_INPUT_HZ % UMH_CARRIER_SYNC_TIMER_HZ == 0u, "carrier timer divider");
_Static_assert(UMH_CARRIER_SYNC_PERIOD_TICKS <= UINT16_MAX, "carrier timer period");

static void timer_stop(void)
{
  HAL_NVIC_DisableIRQ(TIM1_CC_IRQn);
  TIM1->DIER = 0u;
  TIM1->BDTR = 0u;
  TIM1->CCER = 0u;
  TIM1->CR1 = 0u;
  TIM1->SR = 0u;
  HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
}

static void timer_start(uint8_t role)
{
  GPIO_InitTypeDef pin = {
    .Pin = SYNC_IN_Pin,
    .Mode = role == UMH_CARRIER_SYNC_SOURCE ? GPIO_MODE_AF_OD : GPIO_MODE_AF_PP,
    .Pull = GPIO_PULLUP,
    .Speed = GPIO_SPEED_FREQ_LOW,
    .Alternate = GPIO_AF6_TIM1
  };
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM1_FORCE_RESET();
  __HAL_RCC_TIM1_RELEASE_RESET();
  TIM1->CR1 = TIM_CR1_URS;
  TIM1->PSC = TIMER_PSC;
  if (role == UMH_CARRIER_SYNC_SOURCE) {
    TIM1->ARR = UMH_CARRIER_SYNC_PERIOD_TICKS - 1u;
    TIM1->CCR2 = UMH_CARRIER_SYNC_PERIOD_TICKS / 2u;
    TIM1->CCMR1 = TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1;
  } else {
    TIM1->ARR = UINT16_MAX;
    TIM1->CCMR1 = TIM_CCMR1_CC2S_0 | TIM_CCMR1_IC2F_1 | TIM_CCMR1_IC2F_0;
  }
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0u;
  HAL_GPIO_Init(SYNC_IN_GPIO_Port, &pin);
  if (role == UMH_CARRIER_SYNC_SOURCE) {
    /* Source releases high and drives low; the follower latches the driven edge. */
    TIM1->CCER = TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_MOE;
  } else {
    TIM1->CCER = TIM_CCER_CC2E | TIM_CCER_CC2P;
    TIM1->DIER = TIM_DIER_CC2IE;
    HAL_NVIC_SetPriority(TIM1_CC_IRQn, 5u, 0u);
    HAL_NVIC_ClearPendingIRQ(TIM1_CC_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_CC_IRQn);
  }
  TIM1->CR1 |= TIM_CR1_CEN;
}

uint8_t carrier_sync_mode(void) { return mode; }

int carrier_sync_configure(const umh_carrier_sync_config_t *config)
{
  uint32_t primask;
  if (config->mode != UMH_CARRIER_SYNC_OFF) {
    uint32_t timer_hz = HAL_RCC_GetPCLK2Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE2_2) != 0u) timer_hz *= 2u;
    if (timer_hz != TIMER_INPUT_HZ) return -1;
  }
  primask = __get_PRIMASK();
  __disable_irq();
  if (mode != config->mode) {
    if (mode != UMH_CARRIER_SYNC_OFF) {
      timer_stop();
      __HAL_RCC_TIM1_CLK_DISABLE();
    }
    carrier_tracker_arm(&tracker);
    if (config->mode == UMH_CARRIER_SYNC_OFF) {
      system_sync_set_monitor(1u);
    } else {
      system_sync_set_monitor(0u);
      timer_start(config->mode);
    }
    mode = config->mode;
  }
  // Reapplying the follower role explicitly rearms a latched loss.
  if (mode == UMH_CARRIER_SYNC_FOLLOWER && (tracker.flags & UMH_CARRIER_SYNC_LOSS_LATCHED))
    carrier_tracker_arm(&tracker);
  trim = config->trim;
  __set_PRIMASK(primask);
  return 0;
}

void TIM1_CC_IRQHandler(void)
{
  uint32_t status = TIM1->SR;
  if ((status & TIM_SR_CC2IF) != 0u) {
    uint16_t captured = (uint16_t)TIM1->CCR2;
    status |= TIM1->SR;
    if ((status & TIM_SR_CC2OF) == 0u && mode == UMH_CARRIER_SYNC_FOLLOWER)
      carrier_tracker_edge(&tracker, captured, TIM2->CNT);
  }
  if ((status & TIM_SR_CC2OF) != 0u) TIM1->SR = ~TIM_SR_CC2OF;
}

static uint32_t snapshot_tracker(umh_carrier_tracker_t *copy)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t now_us = TIM2->CNT;
  carrier_tracker_poll(&tracker, now_us);
  *copy = tracker;
  __set_PRIMASK(primask);
  return now_us;
}

uint8_t carrier_sync_phase(uint8_t *phase)
{
  uint8_t role = mode;
  *phase = 0u;
  if (role == UMH_CARRIER_SYNC_OFF) return 1u;
  *phase = trim;
  if (role == UMH_CARRIER_SYNC_FOLLOWER) {
    umh_carrier_tracker_t copy;
    uint32_t now_us = snapshot_tracker(&copy);
    if ((copy.flags & UMH_CARRIER_SYNC_TRACKING) == 0u) return 0u;
    *phase = (uint8_t)(*phase + carrier_tracker_delay(&copy, now_us));
  }
  return 1u;
}

void carrier_sync_get_status(umh_carrier_sync_status_t *status)
{
  uint8_t role = mode;
  status->mode = role;
  status->trim = trim;
  status->applied_phase = trim;
  status->flags = 0u;
  status->drift_ppb = 0;
  status->last_edge_age_us = UINT32_MAX;
  status->losses = tracker.losses;
  if (role == UMH_CARRIER_SYNC_FOLLOWER) {
    umh_carrier_tracker_t copy;
    uint32_t now_us = snapshot_tracker(&copy);
    status->flags = copy.flags;
    status->applied_phase = (uint8_t)(trim + carrier_tracker_delay(&copy, now_us));
    status->drift_ppb = carrier_tracker_drift_ppb(&copy);
    status->last_edge_age_us = carrier_tracker_age(&copy, now_us);
    status->losses = copy.losses;
  }
}
