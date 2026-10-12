#ifndef DUMMY_TRANSPORT_USBFS_H
#define DUMMY_TRANSPORT_USBFS_H

#include "dummy_transport.h"
#include "dummy_usb_ids.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Linux-only backend using /sys/bus/usb and /dev/bus/usb ioctls. */
int dummy_usbfs_open(dummy_transport_t *transport);
int dummy_usbfs_reconnect(dummy_transport_t *transport, unsigned attempts,
                          unsigned delay_ms);

#ifdef __cplusplus
}
#endif

#endif
