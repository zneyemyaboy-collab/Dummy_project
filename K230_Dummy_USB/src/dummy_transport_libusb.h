#ifndef DUMMY_TRANSPORT_LIBUSB_H
#define DUMMY_TRANSPORT_LIBUSB_H

#include "dummy_transport.h"
#include "dummy_usb_ids.h"

#ifdef __cplusplus
extern "C" {
#endif

int dummy_libusb_open(dummy_transport_t *transport);
int dummy_libusb_reconnect(dummy_transport_t *transport, unsigned attempts,
                           unsigned delay_ms);

#ifdef __cplusplus
}
#endif

#endif
