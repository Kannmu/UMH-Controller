#include "i2c_bus.h"
#include "i2c.h"
#include "FreeRTOS.h"
#include "semphr.h"

static StaticSemaphore_t storage;
static SemaphoreHandle_t mutex;
static bool stuck;
static uint32_t retry_ms;

void i2c_bus_init(void)
{
  mutex = xSemaphoreCreateMutexStatic(&storage);
}

static void i2c_bus_short_delay(void)
{
  volatile uint32_t n;
  for (n = 0u; n < 240u; ++n)
    __NOP();
}

/* Bit-bang up to 64 SCL cycles while watching SDA.  Many I2C slaves release
 * a stuck SDA only after their current byte/ACK phase has been clocked out;
 * nine clocks are not always enough.  Finish with a STOP and only re-init the
 * peripheral when both lines are actually released. */
static int i2c_bus_recover_impl(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint8_t i;
  int released = 0;
  (void)HAL_I2C_DeInit(&hi2c1);
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Pin = GPIO_PIN_15;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
  i2c_bus_short_delay();
  for (i = 0u; i < 64u; ++i) {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    i2c_bus_short_delay();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    i2c_bus_short_delay();
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) != GPIO_PIN_RESET) {
      released = 1;
      break;
    }
  }
  /* STOP: SDA low while SCL high, then release SDA. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  i2c_bus_short_delay();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
  i2c_bus_short_delay();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  i2c_bus_short_delay();
  released = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) != GPIO_PIN_RESET;
  {
    int scl_high = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) != GPIO_PIN_RESET);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_15);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7);
    MX_I2C1_Init();
    if (released != 0 && scl_high != 0) {

      return 0;
    }

    return -1;
  }
}

bool i2c_acquire(uint32_t ms)
{
  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(ms)) != pdTRUE)
    return false;
  if (stuck) {
    if ((int32_t)(HAL_GetTick() - retry_ms) < 0 || i2c_bus_recover_impl()) {
      if ((int32_t)(HAL_GetTick() - retry_ms) >= 0)
        retry_ms = HAL_GetTick() + 1000;
      xSemaphoreGive(mutex);
      return false;
    }
    stuck = false;
  }
  return true;
}

void i2c_release(bool failed)
{
  // A normal NACK (including an absent display) does not justify bus recovery.
  if (failed &&
      (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY || __HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) ||
       (HAL_I2C_GetError(&hi2c1) & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_DMA)))) {
    if (hi2c1.hdmatx->State == HAL_DMA_STATE_BUSY)
      HAL_DMA_Abort(hi2c1.hdmatx);
    stuck = i2c_bus_recover_impl() != 0;
    retry_ms = HAL_GetTick() + 1000;
  }
  xSemaphoreGive(mutex);
}
