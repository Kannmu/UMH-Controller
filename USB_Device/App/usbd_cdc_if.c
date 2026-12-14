#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "engine.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define SLOTS 16u
static uint8_t rx[SLOTS][64], sizes[SLOTS];
static volatile unsigned head, tail, epoch;
static unsigned offset;
static volatile bool armed, busy, paused;
static uint8_t line[7] = {0, 0xc2, 1, 0, 0, 0, 8};
static int8_t init(void)
{
  head = tail = offset = 0;
  paused = busy = false;
  armed = true;
  epoch++;
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx[0]);
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, NULL, 0);
  return USBD_OK;
}
static int8_t deinit(void)
{
  head = tail = offset = 0;
  armed = busy = false;
  epoch++;
  wake_comms_isr();
  return USBD_OK;
}
static int8_t control(uint8_t cmd, uint8_t *buf, uint16_t len)
{
  if (cmd == CDC_GET_LINE_CODING || cmd == CDC_SET_LINE_CODING) {
    if (len != 7)
      return USBD_FAIL;
    if (cmd == CDC_GET_LINE_CODING)
      memcpy(buf, line, 7);
    else
      memcpy(line, buf, 7);
  }
  return USBD_OK;
}
// Called in the USB IRQ or while it is masked. Leaving OUT unarmed gives
// hardware NAK without ever reusing a slot still owned by the parser.
static void rearm(void)
{
  if (!paused && !armed && head - tail < SLOTS && hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx[head % SLOTS]);
    armed = USBD_CDC_ReceivePacket(&hUsbDeviceFS) == USBD_OK;
  }
}
static int8_t receive(uint8_t *buf, uint32_t *len)
{
  (void)buf;
  armed = false;
  if (*len) {
    sizes[head % SLOTS] = *len;
    __DMB();
    head++;
  }
  rearm();
  wake_comms_isr();
  return USBD_OK;
}
static int8_t complete(uint8_t *p, uint32_t *len, uint8_t ep)
{
  (void)p;
  (void)len;
  (void)ep;
  busy = false;
  wake_comms_isr();
  return USBD_OK;
}
USBD_CDC_ItfTypeDef USBD_Interface_fops_FS = {init, deinit, control, receive, complete};
bool usb_busy(void)
{
  return busy;
}
unsigned usb_epoch(void)
{
  return epoch;
}
bool usb_send(uint8_t *p, unsigned bytes)
{
  bool sent = false;
  taskENTER_CRITICAL();
  if (!busy && hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, p, bytes);
    busy = sent = USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK;
  }
  taskEXIT_CRITICAL();
  return sent;
}
unsigned usb_peek(const uint8_t **p)
{
  if (tail == head)
    return 0;
  __DMB();
  *p = &rx[tail % SLOTS][offset];
  return sizes[tail % SLOTS] - offset;
}
void usb_consume(unsigned n)
{
  offset += n;
  if (offset == sizes[tail % SLOTS]) {
    offset = 0;
    tail++;
    rearm();
  }
}
void usb_pause(bool pause)
{
  taskENTER_CRITICAL();
  paused = pause;
  rearm();
  taskEXIT_CRITICAL();
}
