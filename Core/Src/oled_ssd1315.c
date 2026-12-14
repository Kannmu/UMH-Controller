#include "oled_ssd1315.h"
#include "i2c_bus.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include <string.h>

#define OLED_I2C_ADDRESS 0x78u

static SemaphoreHandle_t oled_dma_sem;
static StaticSemaphore_t oled_dma_sem_mem;
static volatile uint8_t oled_dma_error;

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == &hi2c1 && oled_dma_sem != NULL) {
    BaseType_t woken = pdFALSE;
    (void)xSemaphoreGiveFromISR(oled_dma_sem, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == &hi2c1 && oled_dma_sem != NULL) {
    BaseType_t woken = pdFALSE;
    oled_dma_error = 1u;
    (void)xSemaphoreGiveFromISR(oled_dma_sem, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

/* Compact 5x7 glyphs for the device UI.  The UI intentionally uses ASCII so
 * the firmware does not need a large font or a locale-specific text resource. */
static const uint8_t font_upper[26][5] = {
    {0x7Eu, 0x11u, 0x11u, 0x11u, 0x7Eu}, {0x7Fu, 0x49u, 0x49u, 0x49u, 0x36u},
    {0x3Eu, 0x41u, 0x41u, 0x41u, 0x22u}, {0x7Fu, 0x41u, 0x41u, 0x22u, 0x1Cu},
    {0x7Fu, 0x49u, 0x49u, 0x49u, 0x41u}, {0x7Fu, 0x09u, 0x09u, 0x09u, 0x01u},
    {0x3Eu, 0x41u, 0x49u, 0x49u, 0x7Au}, {0x7Fu, 0x08u, 0x08u, 0x08u, 0x7Fu},
    {0x00u, 0x41u, 0x7Fu, 0x41u, 0x00u}, {0x20u, 0x40u, 0x41u, 0x3Fu, 0x01u},
    {0x7Fu, 0x08u, 0x14u, 0x22u, 0x41u}, {0x7Fu, 0x40u, 0x40u, 0x40u, 0x40u},
    {0x7Fu, 0x02u, 0x0Cu, 0x02u, 0x7Fu}, {0x7Fu, 0x04u, 0x08u, 0x10u, 0x7Fu},
    {0x3Eu, 0x41u, 0x41u, 0x41u, 0x3Eu}, {0x7Fu, 0x09u, 0x09u, 0x09u, 0x06u},
    {0x3Eu, 0x41u, 0x51u, 0x21u, 0x5Eu}, {0x7Fu, 0x09u, 0x19u, 0x29u, 0x46u},
    {0x46u, 0x49u, 0x49u, 0x49u, 0x31u}, {0x01u, 0x01u, 0x7Fu, 0x01u, 0x01u},
    {0x3Fu, 0x40u, 0x40u, 0x40u, 0x3Fu}, {0x1Fu, 0x20u, 0x40u, 0x20u, 0x1Fu},
    {0x7Fu, 0x20u, 0x18u, 0x20u, 0x7Fu}, {0x63u, 0x14u, 0x08u, 0x14u, 0x63u},
    {0x07u, 0x08u, 0x70u, 0x08u, 0x07u}, {0x61u, 0x51u, 0x49u, 0x45u, 0x43u}};
/* Stored already bit-reversed into the framebuffer's LSB-first column order.
 * Deriving that with a 7-bit loop per glyph column cost more than the rest of
 * the character blit together on the 33 Hz repaint path. */
static const uint8_t font_digit[10][5] = {
    {0x3Eu, 0x51u, 0x49u, 0x45u, 0x3Eu}, {0x00u, 0x42u, 0x7Fu, 0x40u, 0x00u},
    {0x62u, 0x51u, 0x49u, 0x45u, 0x42u}, {0x21u, 0x41u, 0x45u, 0x4Bu, 0x31u},
    {0x18u, 0x14u, 0x12u, 0x7Fu, 0x10u}, {0x27u, 0x45u, 0x45u, 0x45u, 0x39u},
    {0x3Cu, 0x4Au, 0x49u, 0x49u, 0x30u}, {0x01u, 0x71u, 0x09u, 0x05u, 0x03u},
    {0x36u, 0x49u, 0x49u, 0x49u, 0x36u}, {0x06u, 0x49u, 0x49u, 0x29u, 0x1Eu}};

static uint8_t glyph_column(char character, uint8_t column)
{
  if (column >= 5u)
    return 0u;
  if (character >= 'A' && character <= 'Z')
    return font_upper[(uint8_t)character - 'A'][column];
  if (character >= 'a' && character <= 'z')
    return font_upper[(uint8_t)character - 'a'][column];
  if (character >= '0' && character <= '9')
    return font_digit[(uint8_t)character - '0'][column];
  switch (character) {
  case ':':
    return column == 1u || column == 3u ? 0x14u : 0u;
  case '.':
    return column == 2u ? 0x40u : 0u;
  case '-':
    return column >= 1u && column <= 3u ? 0x08u : 0u;
  case '/':
    return (uint8_t)(0x40u >> column);
  case '>':
    return column == 0u ? 0x08u : (column == 1u ? 0x14u : (column == 2u ? 0x22u : 0x41u));
  case '#':
    return (uint8_t)((column == 1u || column == 3u) ? 0x7Fu : 0x14u);
  case '%':
    return column == 0u
               ? 0x63u
               : (column == 1u ? 0x14u : (column == 2u ? 0x08u : (column == 3u ? 0x14u : 0x63u)));
  default:
    return 0u;
  }
}

static int send(oled_ssd1315_t *oled, uint8_t control, const uint8_t *data, uint16_t length)
{
  if (length > OLED_WIDTH)
    return OLED_ERROR;
  if (!i2c_acquire(0))
    return OLED_DEFERRED; // EEPROM owns the bus or recovery is in backoff.
  oled->tx_buffer[0] = control;
  memcpy(oled->tx_buffer + 1, data, length);
  (void)xSemaphoreTake(oled_dma_sem, 0);
  oled_dma_error = 0;
  HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
  bool failed =
      HAL_I2C_Master_Transmit_DMA(oled->i2c, OLED_I2C_ADDRESS, oled->tx_buffer, length + 1) != HAL_OK ||
      xSemaphoreTake(oled_dma_sem, pdMS_TO_TICKS(15)) != pdTRUE || oled_dma_error;
  HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
  i2c_release(failed);
  return failed ? OLED_ERROR : OLED_OK;
}

int oled_ssd1315_init(oled_ssd1315_t *oled, I2C_HandleTypeDef *i2c)
{
  static const uint8_t commands[] = {0xAEu, 0xD5u, 0x80u, 0xA8u, 0x3Fu, 0xD3u, 0x00u, 0x40u,
                                     0x8Du, 0x14u, 0x20u, 0x02u, 0xA0u, 0xC0u, 0xDAu, 0x12u,
                                     0x81u, 0x8Fu, 0xD9u, 0xF1u, 0xDBu, 0x40u, 0xA4u, 0xA6u};
  static const uint8_t display_on = 0xAFu;
  int rc;
  if (oled == NULL)
    return OLED_ERROR;
  memset(oled, 0, sizeof(*oled));
  oled->i2c = i2c;
  if (!oled_dma_sem)
    oled_dma_sem = xSemaphoreCreateBinaryStatic(&oled_dma_sem_mem);
  HAL_NVIC_SetPriority(I2C1_EV_IRQn, 6, 0);
  HAL_NVIC_SetPriority(I2C1_ER_IRQn, 6, 0);
  rc = send(oled, 0x00u, commands, sizeof(commands));
  if (rc != OLED_OK)
    return rc;
  oled->initialized = 1;
  oled_ssd1315_clear(oled);
  /* The controller's RAM is not guaranteed to reset with the MCU.  Force a
   * complete first refresh even though the local framebuffer starts at zero. */
  oled->force_full = 1;
  rc = oled_ssd1315_refresh(oled);
  if (rc == OLED_OK)
    rc = send(oled, 0, &display_on, 1);
  if (rc != OLED_OK)
    oled->initialized = 0;
  return rc;
}

void oled_ssd1315_clear(oled_ssd1315_t *oled)
{
  if (oled == NULL)
    return;
  memset(oled->framebuffer, 0, sizeof(oled->framebuffer));
}

void oled_ssd1315_draw_char(oled_ssd1315_t *oled, uint8_t x, uint8_t y, char character, uint8_t inverted)
{
  uint8_t page;
  uint8_t shift;
  uint8_t column;
  if (oled == NULL || x >= OLED_WIDTH || y >= OLED_HEIGHT)
    return;
  page = (uint8_t)(y / 8u);
  shift = (uint8_t)(y % 8u);
  for (column = 0u; column < 6u; ++column) {
    uint16_t index;
    uint8_t value;
    if ((uint16_t)x + column >= OLED_WIDTH)
      break;
    value = column < 5u ? glyph_column(character, column) : 0u;
    if (inverted != 0u)
      value = (uint8_t)~value;
    index = (uint16_t)((uint16_t)page * OLED_WIDTH + x + column);
    if (shift == 0u) {
      oled->framebuffer[index] = value;
    } else {
      uint8_t low_keep = (uint8_t)((1u << shift) - 1u);
      oled->framebuffer[index] =
          (uint8_t)((oled->framebuffer[index] & low_keep) | (uint8_t)(value << shift));
      if ((uint16_t)page + 1u < OLED_PAGES) {
        uint16_t next = (uint16_t)(index + OLED_WIDTH);
        oled->framebuffer[next] =
            (uint8_t)((oled->framebuffer[next] & (uint8_t)~low_keep) | (uint8_t)(value >> (8u - shift)));
      }
    }
  }
}

void oled_ssd1315_draw_text(oled_ssd1315_t *oled, uint8_t x, uint8_t y, const char *text,
                            uint8_t inverted)
{
  if (oled == NULL || text == NULL)
    return;
  while (*text != '\0' && x < OLED_WIDTH) {
    oled_ssd1315_draw_char(oled, x, y, *text++, inverted);
    x = (uint8_t)(x + 6u);
  }
}

int oled_ssd1315_refresh(oled_ssd1315_t *oled)
{
  uint8_t page;
  uint8_t commands[3];
  if (oled == NULL || oled->initialized == 0u)
    return OLED_ERROR;
  for (page = 0u; page < OLED_PAGES; ++page) {
    uint16_t offset = (uint16_t)page * OLED_WIDTH;
    uint8_t first;
    uint8_t last;
    uint8_t span;
    // Send only the span changed since the last successful DMA transfer.
    if (oled->force_full != 0u) {
      first = 0u;
      last = (uint8_t)(OLED_WIDTH - 1u);
    } else {
      first = 0u;
      while (first < OLED_WIDTH && oled->framebuffer[offset + first] == oled->shadow[offset + first])
        ++first;
      if (first >= OLED_WIDTH)
        continue;
      last = (uint8_t)(OLED_WIDTH - 1u);
      while (last > first && oled->framebuffer[offset + last] == oled->shadow[offset + last])
        --last;
    }
    span = (uint8_t)(last - first + 1u);
    commands[0] = (uint8_t)(0xB0u | page);
    commands[1] = (uint8_t)(0x00u | (first & 0x0Fu));
    commands[2] = (uint8_t)(0x10u | (first >> 4u));
    int rc = send(oled, 0, commands, sizeof commands);
    if (rc == OLED_OK)
      rc = send(oled, 0x40, &oled->framebuffer[offset + first], span);
    if (rc != OLED_OK)
      return rc;
    memcpy(&oled->shadow[offset + first], &oled->framebuffer[offset + first], span);
  }
  oled->force_full = 0u;
  return 0;
}
