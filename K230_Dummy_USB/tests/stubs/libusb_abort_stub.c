#include <stdio.h>
#include <stdlib.h>

#include <libusb.h>

static void unexpected_usb_call(void)
{
    fprintf(stderr, "FAIL: dry-run attempted to access libusb\n");
    abort();
}

int libusb_init(libusb_context **context)
{
    (void)context;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}

void libusb_exit(libusb_context *context)
{
    (void)context;
    unexpected_usb_call();
}

libusb_device_handle *libusb_open_device_with_vid_pid(libusb_context *context,
                                                       uint16_t vendor_id,
                                                       uint16_t product_id)
{
    (void)context;
    (void)vendor_id;
    (void)product_id;
    unexpected_usb_call();
    return NULL;
}

void libusb_close(libusb_device_handle *handle)
{
    (void)handle;
    unexpected_usb_call();
}

libusb_device *libusb_get_device(libusb_device_handle *handle)
{
    (void)handle;
    unexpected_usb_call();
    return NULL;
}

int libusb_get_active_config_descriptor(
    libusb_device *device, struct libusb_config_descriptor **config)
{
    (void)device;
    (void)config;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}

int libusb_get_config_descriptor(
    libusb_device *device, uint8_t index,
    struct libusb_config_descriptor **config)
{
    (void)device;
    (void)index;
    (void)config;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}

void libusb_free_config_descriptor(struct libusb_config_descriptor *config)
{
    (void)config;
    unexpected_usb_call();
}

int libusb_set_auto_detach_kernel_driver(libusb_device_handle *handle,
                                         int enable)
{
    (void)handle;
    (void)enable;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}

int libusb_claim_interface(libusb_device_handle *handle, int interface_number)
{
    (void)handle;
    (void)interface_number;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}

int libusb_release_interface(libusb_device_handle *handle,
                             int interface_number)
{
    (void)handle;
    (void)interface_number;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}

int libusb_bulk_transfer(libusb_device_handle *handle, unsigned char endpoint,
                         unsigned char *data, int length, int *transferred,
                         unsigned int timeout)
{
    (void)handle;
    (void)endpoint;
    (void)data;
    (void)length;
    (void)transferred;
    (void)timeout;
    unexpected_usb_call();
    return LIBUSB_ERROR_IO;
}
