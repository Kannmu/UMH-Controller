#include "engine.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdatomic.h>

// Sixteen bounded bursts absorb 6.4–8 ms of host jitter at 40 kHz I/Q.
#define STREAM_SLOTS 16u
static packet_t request, response;
static stream_packet_t stream[STREAM_SLOTS];
static atomic_uint wr, rd, session;
static unsigned tags[STREAM_SLOTS];
stream_packet_t *stream_reserve(void)
{
  return wr - rd < STREAM_SLOTS ? &stream[wr % STREAM_SLOTS] : NULL;
}
void stream_publish(void)
{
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
        if (usb_send((uint8_t *)&response, sizeof(header_t) + response.h.bytes)) {
          reply = false;
          response_tx = true;
        }
      } else if (rd != wr) {
        if (tags[rd % STREAM_SLOTS] != session) {
          rd++;
          continue;
        }
        stream_packet_t *p = &stream[rd % STREAM_SLOTS];
        stream_tx = usb_send((uint8_t *)p, sizeof(header_t) + p->h.bytes);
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
        if (rc != OK || (request.h.op != ENV_FEED && !(request.h.flags & NO_ACK))) {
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
