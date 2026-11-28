#pragma once

#include "can_interface.h"

esp_err_t usb_serial_init(void);
void usb_serial_enable_tx(void);
void usb_serial_submit(const can_tagged_frame_t *frame);
void usb_serial_overflow(uint8_t bus_id);
void usb_serial_account_spi(uint8_t bus_id, uint32_t clock_bits);

void usb_serial_notify_tx_event(void);
int usb_serial_automatic_sid(uint8_t bus_id);
