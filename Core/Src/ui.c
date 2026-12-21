#include "engine.h"
#include "oled_ssd1315.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
static oled_ssd1315_t oled;
static unsigned page;
static void label(unsigned row, const char *s)
{
  oled_ssd1315_draw_text(&oled, 0, row * 8, s, row == 0);
}
static void number(unsigned row, const char *s, uint32_t value)
{
  char b[11];
  unsigned i = 10;
  b[i] = 0;
  do {
    b[--i] = '0' + value % 10;
    value /= 10;
  } while (value);
  label(row, s);
  oled_ssd1315_draw_text(&oled, 126 - 6 * (10 - i), row * 8, b + i, 0);
}
static void hexadecimal(unsigned row, const char *name, unsigned value)
{
  const char digits[] = "0123456789ABCDEF";
  char text[] = {'0', 'x', digits[value >> 4 & 15], digits[value & 15], 0};
  label(row, name);
  oled_ssd1315_draw_text(&oled, 102, row * 8, text, 0);
}
static void draw(void)
{
  status_t s;
  status_snapshot(&s);
  oled_ssd1315_clear(&oled);
  if (!page) {
    label(0, "UMH 84   STATUS");
    static const char *const modes[] = {"IDLE", "DIR", "SEQ", "ENV", "CAL"};
    label(2, "MODE");
    oled_ssd1315_draw_text(&oled, 102, 16, modes[s.mode], 0);
    hexadecimal(3, "FPGA", s.link);
    number(4, "SYNC", s.role);
    number(5, "LOCK", s.locked);
    number(6, "MIC", s.ready);
    number(7, "FIFO", s.fifo);
  } else if (page == 1) {
    label(0, "UMH 84   CALIB");
    number(2, "GEN", s.generation);
    number(3, "STATE", s.cal_state);
    number(4, "PERCENT", s.progress);
    number(5, "CARRIER HZ", carrier_hz);
    label(7, "HOLD K2  START");
  } else {
    label(0, "UMH 84   SYSTEM");
    number(2, "CPU PER MIL", s.load_permille);
    hexadecimal(3, "FAULTS", s.faults);
    number(4, "MISSED", s.missed);
    label(7, "K3  STOP");
  }
}
static void keys(void)
{
  static unsigned hold[4];
  for (unsigned i = 0; i < 4; i++) {
    if (GPIOA->IDR & (1u << i))
      hold[i] = 0;
    else if (hold[i] < 100) {
      if (++hold[i] == 3) {
        if (i < 2)
          page = (page + 2 - i) % 3;
        if (i == 3)
          emergency();
      }
      if (i == 2 && hold[i] == 100 && page == 1)
        request_calibration();
    }
  }
}
static void load(void)
{
  static uint32_t last, previous;
  // Reading the idle counter is constant time. Enumerating tasks scans
  // stack fill patterns with scheduling suspended, delaying TIM7 dispatch.
  uint32_t now = TIM2->CNT, idle = ulTaskGetIdleRunTimeCounter();
  uint32_t elapsed = now - last, free = idle - previous;
  if (elapsed)
    publish_load(free < elapsed ? 1000 - (uint64_t)free * 1000 / elapsed : 0);
  previous = idle;
  last = now;
}
void ui_task(void *unused)
{
  (void)unused;
  uint32_t next = 0, beat = 0;
  for (;;) {
    keys();
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - beat) >= 0) {
      beat = now + 500;
      HAL_GPIO_TogglePin(HEART_GPIO_Port, HEART_Pin);
      load();
    }
    if ((int32_t)(now - next) >= 0) {
      int rc = oled.initialized ? OLED_OK : oled_ssd1315_init(&oled, &hi2c1);
      if (rc == OLED_OK) {
        draw();
        rc = oled_ssd1315_refresh(&oled);
      }
      if (rc == OLED_ERROR) {
        fault(FAULT_OLED);
        oled.initialized = 0;
        next = now + 2000;
      } else
        next = now + 200;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
