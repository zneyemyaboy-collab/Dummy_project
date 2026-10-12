#include "dummy_transport_libusb.h"

#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include <libusb.h>

typedef struct libusb_backend {
    libusb_context *usb;
    libusb_device_handle *handle;
    int claimed;
} libusb_backend_t;

static int map_libusb_error(int error)
{
    if (error == LIBUSB_ERROR_TIMEOUT) {
        return DUMMY_ERR_TIMEOUT;
    }
    if (error == LIBUSB_ERROR_NO_DEVICE) {
        return DUMMY_ERR_DISCONNECTED;
    }
    return DUMMY_ERR_IO;
}

static int libusb_send_packet(void *context, const uint8_t *data,
                              size_t length, uint32_t timeout_ms)
{
    libusb_backend_t *backend = (libusb_backend_t *)context;
    int transferred = 0;
    int rc;

    if (!backend || !backend->handle || length > 64u) {
        return DUMMY_ERR_ARGUMENT;
    }
    rc = libusb_bulk_transfer(backend->handle, DUMMY_USB_BULK_OUT,
                              (unsigned char *)data, (int)length,
                              &transferred, timeout_ms);
    if (rc != LIBUSB_SUCCESS) {
        return map_libusb_error(rc);
    }
    return transferred == (int)length ? DUMMY_OK : DUMMY_ERR_IO;
}

static int libusb_receive_packet(void *context, uint8_t *data, size_t capacity,
                                 size_t *length, uint32_t timeout_ms)
{
    libusb_backend_t *backend = (libusb_backend_t *)context;
    int transferred = 0;
    int rc;

    if (!backend || !backend->handle || capacity == 0u) {
        return DUMMY_ERR_ARGUMENT;
    }
    if (capacity > 64u) {
        capacity = 64u;
    }
    rc = libusb_bulk_transfer(backend->handle, DUMMY_USB_BULK_IN, data,
                              (int)capacity, &transferred, timeout_ms);
    if (rc != LIBUSB_SUCCESS) {
        return map_libusb_error(rc);
    }
    *length = (size_t)transferred;
    return DUMMY_OK;
}

static void libusb_close_backend(void *context)
{
    libusb_backend_t *backend = (libusb_backend_t *)context;
    if (!backend) {
        return;
    }
    if (backend->handle && backend->claimed) {
        libusb_release_interface(backend->handle, DUMMY_USB_INTERFACE);
    }
    if (backend->handle) {
        libusb_close(backend->handle);
    }
    if (backend->usb) {
        libusb_exit(backend->usb);
    }
    free(backend);
}

static const dummy_transport_ops_t LIBUSB_OPS = {
    libusb_send_packet,
    libusb_receive_packet,
    libusb_close_backend
};

static int verify_native_interface(libusb_device_handle *handle)
{
    libusb_device *device = libusb_get_device(handle);
    struct libusb_config_descriptor *config = NULL;
    int rc = libusb_get_active_config_descriptor(device, &config);
    int found_interface = 0;
    int found_native_interface = 0;
    int found_out = 0;
    int found_in = 0;
    uint8_t out_attributes = 0;
    uint8_t in_attributes = 0;
    uint16_t out_max_packet = 0;
    uint16_t in_max_packet = 0;

    if (rc != LIBUSB_SUCCESS) {
        rc = libusb_get_config_descriptor(device, 0, &config);
        if (rc != LIBUSB_SUCCESS) {
            return DUMMY_ERR_INTERFACE;
        }
    }

    for (uint8_t i = 0; i < config->bNumInterfaces; ++i) {
        const struct libusb_interface *iface = &config->interface[i];
        for (int a = 0; a < iface->num_altsetting; ++a) {
            const struct libusb_interface_descriptor *alt = &iface->altsetting[a];
            if (alt->bInterfaceNumber != DUMMY_USB_INTERFACE) {
                continue;
            }
            found_interface = 1;
            if (alt->bInterfaceClass != DUMMY_USB_INTERFACE_CLASS ||
                alt->bInterfaceSubClass != DUMMY_USB_INTERFACE_SUBCLASS) {
                continue;
            }
            found_native_interface = 1;
            for (uint8_t e = 0; e < alt->bNumEndpoints; ++e) {
                const struct libusb_endpoint_descriptor *ep = &alt->endpoint[e];
                if (ep->bEndpointAddress == DUMMY_USB_BULK_OUT) {
                    found_out = 1;
                    out_attributes = ep->bmAttributes;
                    out_max_packet = ep->wMaxPacketSize;
                } else if (ep->bEndpointAddress == DUMMY_USB_BULK_IN) {
                    found_in = 1;
                    in_attributes = ep->bmAttributes;
                    in_max_packet = ep->wMaxPacketSize;
                }
            }
        }
    }
    libusb_free_config_descriptor(config);

    if (!found_interface || !found_native_interface) {
        fprintf(stderr, "[ERROR] interface 2 not found\n");
        return DUMMY_ERR_INTERFACE;
    }
    if (!found_out || !found_in ||
        (out_attributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK ||
        (in_attributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK ||
        out_max_packet != DUMMY_USB_MAX_PACKET_SIZE ||
        in_max_packet != DUMMY_USB_MAX_PACKET_SIZE) {
        fprintf(stderr, "[ERROR] endpoint mismatch\n");
        return DUMMY_ERR_INTERFACE;
    }
    return DUMMY_OK;
}

int dummy_libusb_open(dummy_transport_t *transport)
{
    libusb_backend_t *backend;
    int rc;

    if (!transport) {
        return DUMMY_ERR_ARGUMENT;
    }
    transport->context = NULL;
    transport->ops = NULL;

    printf("[USB] searching VID=%04X PID=%04X\n", DUMMY_USB_VID,
           DUMMY_USB_PID);
    backend = (libusb_backend_t *)calloc(1, sizeof(*backend));
    if (!backend) {
        return DUMMY_ERR_NOMEM;
    }
    rc = libusb_init(&backend->usb);
    if (rc != LIBUSB_SUCCESS) {
        libusb_close_backend(backend);
        return DUMMY_ERR_IO;
    }
    backend->handle = libusb_open_device_with_vid_pid(
        backend->usb, DUMMY_USB_VID, DUMMY_USB_PID);
    if (!backend->handle) {
        libusb_close_backend(backend);
        return DUMMY_ERR_NOT_FOUND;
    }

    rc = verify_native_interface(backend->handle);
    if (rc != DUMMY_OK) {
        libusb_close_backend(backend);
        return rc;
    }

    (void)libusb_set_auto_detach_kernel_driver(backend->handle, 1);
    rc = libusb_claim_interface(backend->handle, DUMMY_USB_INTERFACE);
    if (rc != LIBUSB_SUCCESS) {
        libusb_close_backend(backend);
        return map_libusb_error(rc);
    }
    backend->claimed = 1;
    transport->context = backend;
    transport->ops = &LIBUSB_OPS;

    printf("[USB] device connected\n");
    printf("[USB] interface=%d\n", DUMMY_USB_INTERFACE);
    printf("[USB] bulk_out=0x%02X\n", DUMMY_USB_BULK_OUT);
    printf("[USB] bulk_in=0x%02X\n", DUMMY_USB_BULK_IN);
    return DUMMY_OK;
}

static void sleep_ms(unsigned delay_ms)
{
    struct timespec delay;
    delay.tv_sec = (time_t)(delay_ms / 1000u);
    delay.tv_nsec = (long)(delay_ms % 1000u) * 1000000L;
    nanosleep(&delay, NULL);
}

int dummy_libusb_reconnect(dummy_transport_t *transport, unsigned attempts,
                           unsigned delay_ms)
{
    int rc = DUMMY_ERR_NOT_FOUND;
    if (!transport || attempts == 0u) {
        return DUMMY_ERR_ARGUMENT;
    }
    dummy_transport_close(transport);
    for (unsigned i = 0; i < attempts; ++i) {
        rc = dummy_libusb_open(transport);
        if (rc == DUMMY_OK) {
            return DUMMY_OK;
        }
        if (i + 1u < attempts) {
            sleep_ms(delay_ms);
        }
    }
    return rc;
}
