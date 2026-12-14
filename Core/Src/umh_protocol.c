#include "engine.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdatomic.h>

#define STREAM_SLOTS 4u
static packet_t request, response, stream[STREAM_SLOTS];
static atomic_uint wr, rd, session;
static unsigned tags[STREAM_SLOTS];
packet_t *stream_reserve(void)
{
  return wr - rd < STREAM_SLOTS ? &stream[wr % STREAM_SLOTS] : NULL;
}
void stream_publish(packet_t *p)
{
  (void)p;
  tags[wr % STREAM_SLOTS] = session;
  wr++;
  wake_comms();
}
void stream_reset(void)
{
  session++;
  wake_comms();
}

// The endpoint may split or concatenate any number of frames. Only a
// partial frame is assembled here. Never release an IN slot before DataIn.
static unsigned used;
static bool complete_frame(void)
{

  const uint8_t *p;
  for (;;) {
    taskENTER_CRITICAL();
    unsigned n = usb_peek(&p);
    if (!n) {
      taskEXIT_CRITICAL();
      return false;
    }
    bool ready;
    unsigned take = v8_parse(&request, &used, p, n, &ready);
    usb_consume(take);
    taskEXIT_CRITICAL();
    if (ready) {
      used = 0;
      return true;
    }
  }
}
static bool send_packet(packet_t *p)
{
  return usb_send((uint8_t *)p, sizeof(header_t) + p->h.bytes);
}
void comms_task(void *unused)
{
  (void)unused;
  unsigned epoch = usb_epoch();
  bool pending = false, reply = false, stream_tx = false, response_tx = false;
  MX_USB_Device_Init();
  for (;;) {
    if (epoch != usb_epoch()) {
      epoch = usb_epoch();
      used = 0;
      pending = reply = stream_tx = response_tx = false;
      rd = wr;
      usb_pause(false);
    }
    if (!usb_busy()) {
      if (stream_tx) {
        rd++;
        stream_tx = false;
      }
      response_tx = false;
      if (reply) {
        if (send_packet(&response)) {
          reply = false;
          response_tx = true;
        }
      } else if (rd != wr) {
        if (tags[rd % STREAM_SLOTS] != session) {
          rd++;
          continue;
        }
        stream_tx = send_packet(&stream[rd % STREAM_SLOTS]);
      }
    }
    if (!reply && !response_tx && (pending ? envelope_room(request.h.bytes) : complete_frame())) {
      if (epoch != usb_epoch())
        continue;
      response.h.bytes = 0;
      int rc = route(&request, &response);
      if (request.h.op == ENV_FEED && rc == BUSY) {
        pending = true;
        usb_pause(true);
      } else {
        if (pending)
          usb_pause(false);
        pending = false;
        if (request.h.op != ENV_FEED || rc != OK) {
          response.h =
              (header_t){V8_MAGIC, request.h.op, rc, request.h.seq, rc ? 0 : response.h.bytes, 0};
          reply = true;
        }
        continue;
      }
    }
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
  }
}
