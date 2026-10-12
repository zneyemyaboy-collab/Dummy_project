#ifndef TEST_STUB_LIBUSB_H
#define TEST_STUB_LIBUSB_H

/*
 * Compile-only declarations for hosts that do not have libusb development
 * headers. This file is never linked into the K230 target binary.
 */

#include <stdint.h>

typedef struct libusb_context libusb_context;
typedef struct libusb_device libusb_device;
typedef struct libusb_device_handle libusb_device_handle;

struct libusb_endpoint_descriptor {
    uint8_t bEndpointAddress;
    uint8_t bmAttributes;
    uint16_t wMaxPacketSize;
};

struct libusb_interface_descriptor {
    uint8_t bInterfaceNumber;
    uint8_t bInterfaceClass;
    uint8_t bInterfaceSubClass;
    uint8_t bNumEndpoints;
    const struct libusb_endpoint_descriptor *endpoint;
};

struct libusb_interface {
    const struct libusb_interface_descriptor *altsetting;
    int num_altsetting;
};

struct libusb_config_descriptor {
    uint8_t bNumInterfaces;
    const struct libusb_interface *interface;
};

enum {
    LIBUSB_SUCCESS = 0,
    LIBUSB_ERROR_IO = -1,
    LIBUSB_ERROR_NO_DEVICE = -4,
    LIBUSB_ERROR_TIMEOUT = -7,
    LIBUSB_TRANSFER_TYPE_BULK = 2,
    LIBUSB_TRANSFER_TYPE_MASK = 3
};

int libusb_init(libusb_context **context);
void libusb_exit(libusb_context *context);
libusb_device_handle *libusb_open_device_with_vid_pid(libusb_context *context,
                                                       uint16_t vendor_id,
                                                       uint16_t product_id);
void libusb_close(libusb_device_handle *handle);
libusb_device *libusb_get_device(libusb_device_handle *handle);
int libusb_get_active_config_descriptor(
    libusb_device *device, struct libusb_config_descriptor **config);
int libusb_get_config_descriptor(
    libusb_device *device, uint8_t index,
    struct libusb_config_descriptor **config);
void libusb_free_config_descriptor(struct libusb_config_descriptor *config);
int libusb_set_auto_detach_kernel_driver(libusb_device_handle *handle,
                                         int enable);
int libusb_claim_interface(libusb_device_handle *handle, int interface_number);
int libusb_release_interface(libusb_device_handle *handle,
                             int interface_number);
int libusb_bulk_transfer(libusb_device_handle *handle, unsigned char endpoint,
                         unsigned char *data, int length, int *transferred,
                         unsigned int timeout);

#endif
