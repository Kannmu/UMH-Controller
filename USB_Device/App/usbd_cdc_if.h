#pragma once
#include "usbd_cdc.h"
#include <stdbool.h>
extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;
bool usb_send(uint8_t *p, unsigned bytes);
bool usb_busy(void);
unsigned usb_epoch(void);
unsigned usb_peek(const uint8_t **p);
void usb_consume(unsigned n);
void usb_pause(bool pause);
