#include "dummy_transport_usbfs.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#ifndef PATH_MAX
#define PATH_MAX 4096
#endif

#ifndef O_CLOEXEC
#define O_CLOEXEC 0
#endif

/* Linux asm-generic ioctl encoding, used by RISC-V. */
#define DUMMY_IOC_NRBITS 8u
#define DUMMY_IOC_TYPEBITS 8u
#define DUMMY_IOC_SIZEBITS 14u
#define DUMMY_IOC_NRSHIFT 0u
#define DUMMY_IOC_TYPESHIFT (DUMMY_IOC_NRSHIFT + DUMMY_IOC_NRBITS)
#define DUMMY_IOC_SIZESHIFT (DUMMY_IOC_TYPESHIFT + DUMMY_IOC_TYPEBITS)
#define DUMMY_IOC_DIRSHIFT (DUMMY_IOC_SIZESHIFT + DUMMY_IOC_SIZEBITS)
#define DUMMY_IOC_WRITE 1u
#define DUMMY_IOC_READ 2u
#define DUMMY_IOC(dir, type, nr, size)                                      \
    (((unsigned long)(dir) << DUMMY_IOC_DIRSHIFT) |                         \
     ((unsigned long)(type) << DUMMY_IOC_TYPESHIFT) |                       \
     ((unsigned long)(nr) << DUMMY_IOC_NRSHIFT) |                           \
     ((unsigned long)(size) << DUMMY_IOC_SIZESHIFT))
#define DUMMY_IOWR(type, nr, object_type)                                   \
    DUMMY_IOC(DUMMY_IOC_READ | DUMMY_IOC_WRITE, (type), (nr),               \
              sizeof(object_type))
#define DUMMY_IOR(type, nr, object_type)                                    \
    DUMMY_IOC(DUMMY_IOC_READ, (type), (nr), sizeof(object_type))

typedef struct usbfs_control_transfer {
    uint8_t request_type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
    uint16_t length;
    uint32_t timeout_ms;
    void *data;
} usbfs_control_transfer_t;

typedef struct usbfs_bulk_transfer {
    unsigned endpoint;
    unsigned length;
    unsigned timeout_ms;
    void *data;
} usbfs_bulk_transfer_t;

#define USBFS_CONTROL DUMMY_IOWR('U', 0, usbfs_control_transfer_t)
#define USBFS_BULK DUMMY_IOWR('U', 2, usbfs_bulk_transfer_t)
#define USBFS_CLAIM_INTERFACE DUMMY_IOR('U', 15, unsigned int)
#define USBFS_RELEASE_INTERFACE DUMMY_IOR('U', 16, unsigned int)

#define USB_REQUEST_GET_DESCRIPTOR 0x06u
#define USB_REQUEST_TYPE_DEVICE_IN 0x80u
#define USB_DESCRIPTOR_CONFIGURATION 0x02u
#define USB_DESCRIPTOR_INTERFACE 0x04u
#define USB_DESCRIPTOR_ENDPOINT 0x05u
#define USB_ENDPOINT_TRANSFER_MASK 0x03u
#define USB_ENDPOINT_TRANSFER_BULK 0x02u
#define USB_CONFIG_HEADER_LENGTH 9u
#define USB_DESCRIPTOR_LIMIT 4096u

typedef struct usbfs_backend {
    int fd;
    int claimed;
} usbfs_backend_t;

static int map_errno_value(int error)
{
    if (error == ETIMEDOUT) {
        return DUMMY_ERR_TIMEOUT;
    }
#ifdef ESHUTDOWN
    if (error == ESHUTDOWN) {
        return DUMMY_ERR_DISCONNECTED;
    }
#endif
    if (error == ENODEV || error == ENOENT) {
        return DUMMY_ERR_DISCONNECTED;
    }
    return DUMMY_ERR_IO;
}

static int read_number_file(const char *path, int base, unsigned *value)
{
    FILE *stream;
    char text[32];
    char *end = NULL;
    unsigned long parsed;

    if (!path || !value) {
        return DUMMY_ERR_ARGUMENT;
    }
    stream = fopen(path, "r");
    if (!stream) {
        return DUMMY_ERR_IO;
    }
    if (!fgets(text, sizeof(text), stream)) {
        fclose(stream);
        return DUMMY_ERR_IO;
    }
    fclose(stream);
    errno = 0;
    parsed = strtoul(text, &end, base);
    if (errno != 0 || end == text || parsed > UINT_MAX) {
        return DUMMY_ERR_IO;
    }
    *value = (unsigned)parsed;
    return DUMMY_OK;
}

static int make_sysfs_path(char *path, size_t capacity, const char *device,
                           const char *attribute)
{
    int count = snprintf(path, capacity, "/sys/bus/usb/devices/%s/%s",
                         device, attribute);
    return count > 0 && (size_t)count < capacity ? DUMMY_OK : DUMMY_ERR_IO;
}

static int find_device_node(char *path, size_t capacity)
{
    DIR *directory = opendir("/sys/bus/usb/devices");
    struct dirent *entry;
    int result = DUMMY_ERR_NOT_FOUND;

    if (!directory) {
        return DUMMY_ERR_IO;
    }
    while ((entry = readdir(directory)) != NULL) {
        char attribute_path[PATH_MAX];
        unsigned vendor;
        unsigned product;
        unsigned bus;
        unsigned device;

        if (entry->d_name[0] == '.') {
            continue;
        }
        if (make_sysfs_path(attribute_path, sizeof(attribute_path),
                            entry->d_name, "idVendor") != DUMMY_OK ||
            read_number_file(attribute_path, 16, &vendor) != DUMMY_OK ||
            vendor != DUMMY_USB_VID) {
            continue;
        }
        if (make_sysfs_path(attribute_path, sizeof(attribute_path),
                            entry->d_name, "idProduct") != DUMMY_OK ||
            read_number_file(attribute_path, 16, &product) != DUMMY_OK ||
            product != DUMMY_USB_PID) {
            continue;
        }
        if (make_sysfs_path(attribute_path, sizeof(attribute_path),
                            entry->d_name, "busnum") != DUMMY_OK ||
            read_number_file(attribute_path, 10, &bus) != DUMMY_OK ||
            make_sysfs_path(attribute_path, sizeof(attribute_path),
                            entry->d_name, "devnum") != DUMMY_OK ||
            read_number_file(attribute_path, 10, &device) != DUMMY_OK) {
            result = DUMMY_ERR_IO;
            break;
        }
        {
            int count = snprintf(path, capacity, "/dev/bus/usb/%03u/%03u",
                                 bus, device);
            result = count > 0 && (size_t)count < capacity
                         ? DUMMY_OK
                         : DUMMY_ERR_IO;
        }
        break;
    }
    closedir(directory);
    return result;
}

static int control_get_configuration_descriptor(int fd, uint8_t *data,
                                                uint16_t length)
{
    usbfs_control_transfer_t transfer;
    int transferred;

    memset(&transfer, 0, sizeof(transfer));
    transfer.request_type = USB_REQUEST_TYPE_DEVICE_IN;
    transfer.request = USB_REQUEST_GET_DESCRIPTOR;
    transfer.value = (uint16_t)(USB_DESCRIPTOR_CONFIGURATION << 8);
    transfer.length = length;
    transfer.timeout_ms = 1000u;
    transfer.data = data;
    transferred = ioctl(fd, USBFS_CONTROL, &transfer);
    if (transferred < 0) {
        return map_errno_value(errno);
    }
    return transferred == (int)length ? DUMMY_OK : DUMMY_ERR_INTERFACE;
}

static uint16_t get_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static int verify_native_interface(int fd)
{
    uint8_t header[USB_CONFIG_HEADER_LENGTH];
    uint8_t *descriptors = NULL;
    size_t total_length;
    size_t offset;
    int current_target = 0;
    int found_interface = 0;
    int found_native_interface = 0;
    int found_out = 0;
    int found_in = 0;
    int result;

    result = control_get_configuration_descriptor(fd, header,
                                                  sizeof(header));
    if (result != DUMMY_OK || header[0] < USB_CONFIG_HEADER_LENGTH ||
        header[1] != USB_DESCRIPTOR_CONFIGURATION) {
        return DUMMY_ERR_INTERFACE;
    }
    total_length = get_u16_le(&header[2]);
    if (total_length < sizeof(header) || total_length > USB_DESCRIPTOR_LIMIT) {
        return DUMMY_ERR_INTERFACE;
    }
    descriptors = (uint8_t *)malloc(total_length);
    if (!descriptors) {
        return DUMMY_ERR_NOMEM;
    }
    result = control_get_configuration_descriptor(
        fd, descriptors, (uint16_t)total_length);
    if (result != DUMMY_OK) {
        free(descriptors);
        return result;
    }

    for (offset = 0u; offset + 2u <= total_length;) {
        const uint8_t descriptor_length = descriptors[offset];
        const uint8_t descriptor_type = descriptors[offset + 1u];
        if (descriptor_length < 2u || offset + descriptor_length > total_length) {
            result = DUMMY_ERR_INTERFACE;
            goto done;
        }
        if (descriptor_type == USB_DESCRIPTOR_INTERFACE &&
            descriptor_length >= 9u) {
            const uint8_t interface_number = descriptors[offset + 2u];
            const uint8_t alternate_setting = descriptors[offset + 3u];
            const uint8_t interface_class = descriptors[offset + 5u];
            const uint8_t interface_subclass = descriptors[offset + 6u];
            current_target = interface_number == DUMMY_USB_INTERFACE &&
                             alternate_setting == 0u;
            if (current_target) {
                found_interface = 1;
                if (interface_class == DUMMY_USB_INTERFACE_CLASS &&
                    interface_subclass == DUMMY_USB_INTERFACE_SUBCLASS) {
                    found_native_interface = 1;
                } else {
                    current_target = 0;
                }
            }
        } else if (descriptor_type == USB_DESCRIPTOR_ENDPOINT &&
                   descriptor_length >= 7u && current_target) {
            const uint8_t endpoint = descriptors[offset + 2u];
            const uint8_t attributes = descriptors[offset + 3u];
            const uint16_t max_packet = get_u16_le(&descriptors[offset + 4u]);
            if ((attributes & USB_ENDPOINT_TRANSFER_MASK) ==
                    USB_ENDPOINT_TRANSFER_BULK &&
                max_packet == DUMMY_USB_MAX_PACKET_SIZE) {
                if (endpoint == DUMMY_USB_BULK_OUT) {
                    found_out = 1;
                } else if (endpoint == DUMMY_USB_BULK_IN) {
                    found_in = 1;
                }
            }
        }
        offset += descriptor_length;
    }
    result = found_interface && found_native_interface && found_out && found_in
                 ? DUMMY_OK
                 : DUMMY_ERR_INTERFACE;

done:
    free(descriptors);
    if (result != DUMMY_OK) {
        if (!found_interface || !found_native_interface) {
            fprintf(stderr, "[ERROR] interface 2 not found\n");
        } else {
            fprintf(stderr, "[ERROR] endpoint mismatch\n");
        }
    }
    return result;
}

static int usbfs_send_packet(void *context, const uint8_t *data,
                             size_t length, uint32_t timeout_ms)
{
    usbfs_backend_t *backend = (usbfs_backend_t *)context;
    usbfs_bulk_transfer_t transfer;
    int transferred;

    if (!backend || backend->fd < 0 || !data ||
        length > DUMMY_USB_MAX_PACKET_SIZE) {
        return DUMMY_ERR_ARGUMENT;
    }
    transfer.endpoint = DUMMY_USB_BULK_OUT;
    transfer.length = (unsigned)length;
    transfer.timeout_ms = timeout_ms;
    transfer.data = (void *)data;
    transferred = ioctl(backend->fd, USBFS_BULK, &transfer);
    if (transferred < 0) {
        return map_errno_value(errno);
    }
    return transferred == (int)length ? DUMMY_OK : DUMMY_ERR_IO;
}

static int usbfs_receive_packet(void *context, uint8_t *data, size_t capacity,
                                size_t *length, uint32_t timeout_ms)
{
    usbfs_backend_t *backend = (usbfs_backend_t *)context;
    usbfs_bulk_transfer_t transfer;
    int transferred;

    if (!backend || backend->fd < 0 || !data || !length || capacity == 0u) {
        return DUMMY_ERR_ARGUMENT;
    }
    if (capacity > DUMMY_USB_MAX_PACKET_SIZE) {
        capacity = DUMMY_USB_MAX_PACKET_SIZE;
    }
    transfer.endpoint = DUMMY_USB_BULK_IN;
    transfer.length = (unsigned)capacity;
    transfer.timeout_ms = timeout_ms;
    transfer.data = data;
    transferred = ioctl(backend->fd, USBFS_BULK, &transfer);
    if (transferred < 0) {
        return map_errno_value(errno);
    }
    *length = (size_t)transferred;
    return DUMMY_OK;
}

static void usbfs_close_backend(void *context)
{
    usbfs_backend_t *backend = (usbfs_backend_t *)context;
    if (!backend) {
        return;
    }
    if (backend->fd >= 0) {
        if (backend->claimed) {
            unsigned interface_number = DUMMY_USB_INTERFACE;
            (void)ioctl(backend->fd, USBFS_RELEASE_INTERFACE,
                        &interface_number);
        }
        close(backend->fd);
    }
    free(backend);
}

static const dummy_transport_ops_t USBFS_OPS = {
    usbfs_send_packet,
    usbfs_receive_packet,
    usbfs_close_backend
};

int dummy_usbfs_open(dummy_transport_t *transport)
{
    usbfs_backend_t *backend;
    char device_path[PATH_MAX];
    unsigned interface_number = DUMMY_USB_INTERFACE;
    int result;

    if (!transport) {
        return DUMMY_ERR_ARGUMENT;
    }
    transport->context = NULL;
    transport->ops = NULL;
    printf("[USB] searching VID=%04X PID=%04X\n", DUMMY_USB_VID,
           DUMMY_USB_PID);

    result = find_device_node(device_path, sizeof(device_path));
    if (result != DUMMY_OK) {
        return result;
    }
    backend = (usbfs_backend_t *)calloc(1u, sizeof(*backend));
    if (!backend) {
        return DUMMY_ERR_NOMEM;
    }
    backend->fd = -1;
    backend->fd = open(device_path, O_RDWR | O_CLOEXEC);
    if (backend->fd < 0) {
        result = errno == EACCES ? DUMMY_ERR_IO : map_errno_value(errno);
        usbfs_close_backend(backend);
        return result;
    }
    result = verify_native_interface(backend->fd);
    if (result != DUMMY_OK) {
        usbfs_close_backend(backend);
        return result;
    }
    if (ioctl(backend->fd, USBFS_CLAIM_INTERFACE, &interface_number) < 0) {
        result = map_errno_value(errno);
        usbfs_close_backend(backend);
        return result;
    }
    backend->claimed = 1;
    transport->context = backend;
    transport->ops = &USBFS_OPS;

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

int dummy_usbfs_reconnect(dummy_transport_t *transport, unsigned attempts,
                          unsigned delay_ms)
{
    int result = DUMMY_ERR_NOT_FOUND;
    unsigned attempt;
    if (!transport || attempts == 0u) {
        return DUMMY_ERR_ARGUMENT;
    }
    dummy_transport_close(transport);
    for (attempt = 0u; attempt < attempts; ++attempt) {
        result = dummy_usbfs_open(transport);
        if (result == DUMMY_OK) {
            return DUMMY_OK;
        }
        if (attempt + 1u < attempts) {
            sleep_ms(delay_ms);
        }
    }
    return result;
}
