#ifndef USB_MAIN_H
#define USB_MAIN_H

#include <stdint.h>
#include <stdbool.h>

void usb_cdc_init(void);
void usb_cdc_write(const void *p_buf, uint16_t length);
bool is_usb_working(void);

#define USB_STATUS_PROTOCOL_VERSION 1u
#define USB_STATUS_SIZE             6u

/* Status bytes:
 *  [0] protocol version
 *  [1] VBUS: 0 = not detected, 1 = detected, 2 = detected and USB regulator ready
 *  [2] USBD peripheral enabled
 *  [3] USBD peripheral started
 *  [4] app_usbd core state (app_usbd_state_t)
 *  [5] CDC port opened by the host */
void usb_main_get_status(uint8_t status[USB_STATUS_SIZE]);

#endif
