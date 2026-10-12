/*
 * CanMV K230 v1.8 / RT-Smart CherryUSB host adapter for Dummy V2.
 *
 * This driver matches only VID:PID 1209:0D32 and interface 2 with the
 * confirmed Native Fibre Bulk endpoints. It exposes one raw packet device as
 * /dev/dummyusb0. Protocol and endpoint safety checks remain in user space.
 */

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <dfs.h>
#include <dfs_file.h>
#include <rtthread.h>

#include "usb_util.h"
#include "usbh_core.h"

#define DUMMY_USB_VID 0x1209u
#define DUMMY_USB_PID 0x0D32u
#define DUMMY_USB_INTERFACE 2u
#define DUMMY_USB_CLASS 0x00u
#define DUMMY_USB_SUBCLASS 0x01u
#define DUMMY_USB_BULK_OUT 0x03u
#define DUMMY_USB_BULK_IN 0x83u
#define DUMMY_USB_PACKET_SIZE 64u
#define DUMMY_USB_TIMEOUT_MS 200u
#define DUMMY_USB_MAX_DEVICES 1u

struct usbh_dummy_fibre {
    struct usbh_hubport *hport;
    struct usb_endpoint_descriptor *bulkin;
    struct usb_endpoint_descriptor *bulkout;
    struct usbh_urb bulkin_urb;
    struct usbh_urb bulkout_urb;
    uint8_t intf;
    uint8_t minor;
    volatile uint8_t connected;
};

struct dummy_fibre_device {
    struct rt_device device;
    struct rt_mutex io_lock;
    struct usbh_dummy_fibre *usb_class;
    uint8_t registered;
};

static struct usbh_dummy_fibre g_classes[DUMMY_USB_MAX_DEVICES];
static struct dummy_fibre_device g_devices[DUMMY_USB_MAX_DEVICES];
static uint32_t g_in_use;

static struct usbh_dummy_fibre *dummy_class_allocate(void)
{
    unsigned index;
    for (index = 0u; index < DUMMY_USB_MAX_DEVICES; ++index) {
        if ((g_in_use & (1u << index)) == 0u) {
            g_in_use |= 1u << index;
            memset(&g_classes[index], 0, sizeof(g_classes[index]));
            g_classes[index].minor = (uint8_t)index;
            return &g_classes[index];
        }
    }
    return RT_NULL;
}

static void dummy_class_release(struct usbh_dummy_fibre *usb_class)
{
    const unsigned index = usb_class->minor;
    if (index < DUMMY_USB_MAX_DEVICES) {
        g_in_use &= ~(1u << index);
        memset(usb_class, 0, sizeof(*usb_class));
    }
}

static int dummy_device_open(struct dfs_fd *file)
{
    (void)file;
    return 0;
}

static int dummy_device_close(struct dfs_fd *file)
{
    (void)file;
    return 0;
}

static int dummy_device_read(struct dfs_fd *file, void *buffer, size_t count)
{
    struct rt_device *device;
    struct dummy_fibre_device *wrapper;
    struct usbh_dummy_fibre *usb_class;
    int result;

    if (!file || !buffer || count == 0u) {
        return -EINVAL;
    }
    device = (struct rt_device *)file->fnode->data;
    if (!device) {
        return -ENODEV;
    }
    wrapper = rt_container_of(device, struct dummy_fibre_device, device);
    usb_class = wrapper->usb_class;
    if (!usb_class || !usb_class->connected || !usb_class->bulkin) {
        return -ENODEV;
    }
    if (count > DUMMY_USB_PACKET_SIZE) {
        count = DUMMY_USB_PACKET_SIZE;
    }
    if (rt_mutex_take(&wrapper->io_lock,
                      rt_tick_from_millisecond(DUMMY_USB_TIMEOUT_MS)) != RT_EOK) {
        return -ETIMEDOUT;
    }
    usbh_bulk_urb_fill(&usb_class->bulkin_urb, usb_class->hport,
                       usb_class->bulkin, buffer, (uint32_t)count,
                       DUMMY_USB_TIMEOUT_MS, RT_NULL, RT_NULL);
    result = usbh_submit_urb(&usb_class->bulkin_urb);
    if (result == 0) {
        result = (int)usb_class->bulkin_urb.actual_length;
    } else if (result == -USB_ERR_TIMEOUT) {
        /*
         * usb.Serial.read() keeps calling read(2) until its requested length
         * is full. Returning zero here preserves a short Fibre ACK already
         * collected by that wrapper; a negative timeout would discard it.
         */
        result = 0;
    }
    rt_mutex_release(&wrapper->io_lock);
    return result;
}

static int dummy_device_write(struct dfs_fd *file, const void *buffer,
                              size_t count)
{
    struct rt_device *device;
    struct dummy_fibre_device *wrapper;
    struct usbh_dummy_fibre *usb_class;
    int result;

    if (!file || (!buffer && count != 0u) || count > DUMMY_USB_PACKET_SIZE) {
        return -EINVAL;
    }
    device = (struct rt_device *)file->fnode->data;
    if (!device) {
        return -ENODEV;
    }
    wrapper = rt_container_of(device, struct dummy_fibre_device, device);
    usb_class = wrapper->usb_class;
    if (!usb_class || !usb_class->connected || !usb_class->bulkout) {
        return -ENODEV;
    }
    if (rt_mutex_take(&wrapper->io_lock,
                      rt_tick_from_millisecond(DUMMY_USB_TIMEOUT_MS)) != RT_EOK) {
        return -ETIMEDOUT;
    }
    usbh_bulk_urb_fill(&usb_class->bulkout_urb, usb_class->hport,
                       usb_class->bulkout, (uint8_t *)buffer, (uint32_t)count,
                       DUMMY_USB_TIMEOUT_MS, RT_NULL, RT_NULL);
    result = usbh_submit_urb(&usb_class->bulkout_urb);
    if (result == 0) {
        result = (int)usb_class->bulkout_urb.actual_length;
    }
    rt_mutex_release(&wrapper->io_lock);
    return result;
}

static int dummy_device_ioctl(struct dfs_fd *file, int command, void *argument)
{
    (void)file;
    (void)command;
    (void)argument;
    return -ENOSYS;
}

static const struct dfs_file_ops g_dummy_file_ops = {
    .open = dummy_device_open,
    .close = dummy_device_close,
    .ioctl = dummy_device_ioctl,
    .read = dummy_device_read,
    .write = dummy_device_write,
};

static int dummy_device_register(struct usbh_dummy_fibre *usb_class)
{
    struct dummy_fibre_device *wrapper = &g_devices[usb_class->minor];
    char name[16];
    int result;

    if (wrapper->registered) {
        return -EBUSY;
    }
    memset(wrapper, 0, sizeof(*wrapper));
    wrapper->usb_class = usb_class;
    wrapper->device.type = RT_Device_Class_Char;
    wrapper->device.user_data = usb_class;
    snprintf(name, sizeof(name), "dummyusb%u", usb_class->minor);
    result = rt_mutex_init(&wrapper->io_lock, "dummyusb", RT_IPC_FLAG_FIFO);
    if (result != RT_EOK) {
        return result;
    }
    result = rt_device_register(&wrapper->device, name, RT_DEVICE_FLAG_RDWR);
    if (result != RT_EOK) {
        rt_mutex_detach(&wrapper->io_lock);
        memset(wrapper, 0, sizeof(*wrapper));
        return result;
    }
    /*
     * rt_device_register() deliberately resets device.fops to RT_NULL when
     * RT_USING_POSIX is enabled.  Install the DFS operations only after the
     * registration call; otherwise devfs falls back to rt_device_open() and
     * dereferences the unset device.ops pointer.
     */
    wrapper->device.fops = &g_dummy_file_ops;
    wrapper->registered = 1u;
    rt_kprintf("[USB] registered /dev/%s\n", name);
    return 0;
}

static void dummy_device_unregister(struct usbh_dummy_fibre *usb_class)
{
    struct dummy_fibre_device *wrapper = &g_devices[usb_class->minor];
    if (!wrapper->registered) {
        return;
    }
    /* A killed in-flight URB releases this lock before teardown continues. */
    rt_mutex_take(&wrapper->io_lock, RT_WAITING_FOREVER);
    rt_device_unregister(&wrapper->device);
    wrapper->registered = 0u;
    wrapper->usb_class = RT_NULL;
    rt_mutex_release(&wrapper->io_lock);
    rt_mutex_detach(&wrapper->io_lock);
    memset(wrapper, 0, sizeof(*wrapper));
}

static int dummy_class_connect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usbh_dummy_fibre *usb_class;
    struct usbh_interface_altsetting *setting;
    unsigned index;
    int result;

    if (!hport || intf >= CONFIG_USBHOST_MAX_INTERFACES) {
        return -USB_ERR_INVAL;
    }
    setting = &hport->config.intf[intf].altsetting[0];
    if (setting->intf_desc.bInterfaceNumber != DUMMY_USB_INTERFACE ||
        setting->intf_desc.bInterfaceClass != DUMMY_USB_CLASS ||
        setting->intf_desc.bInterfaceSubClass != DUMMY_USB_SUBCLASS) {
        return -USB_ERR_INVAL;
    }
    usb_class = dummy_class_allocate();
    if (!usb_class) {
        return -USB_ERR_NOMEM;
    }
    usb_class->hport = hport;
    usb_class->intf = intf;
    hport->config.intf[intf].priv = usb_class;

    for (index = 0u; index < setting->intf_desc.bNumEndpoints; ++index) {
        struct usb_endpoint_descriptor *endpoint = &setting->ep[index].ep_desc;
        if (USB_GET_ENDPOINT_TYPE(endpoint->bmAttributes) !=
                USB_ENDPOINT_TYPE_BULK ||
            USB_GET_MAXPACKETSIZE(endpoint->wMaxPacketSize) !=
                DUMMY_USB_PACKET_SIZE) {
            continue;
        }
        if (endpoint->bEndpointAddress == DUMMY_USB_BULK_IN) {
            USBH_EP_INIT(usb_class->bulkin, endpoint);
        } else if (endpoint->bEndpointAddress == DUMMY_USB_BULK_OUT) {
            USBH_EP_INIT(usb_class->bulkout, endpoint);
        }
    }
    if (!usb_class->bulkin || !usb_class->bulkout) {
        result = -USB_ERR_INVAL;
        goto fail;
    }
    snprintf(hport->config.intf[intf].devname,
             CONFIG_USBHOST_DEV_NAMELEN, "/dev/dummyusb%u",
             usb_class->minor);
    usb_class->connected = 1u;
    result = dummy_device_register(usb_class);
    if (result != 0) {
        goto fail;
    }
    return 0;

fail:
    usb_class->connected = 0u;
    hport->config.intf[intf].priv = RT_NULL;
    dummy_class_release(usb_class);
    return result;
}

static int dummy_class_disconnect(struct usbh_hubport *hport, uint8_t intf)
{
    struct usbh_dummy_fibre *usb_class;
    if (!hport || intf >= CONFIG_USBHOST_MAX_INTERFACES) {
        return -USB_ERR_INVAL;
    }
    usb_class = (struct usbh_dummy_fibre *)hport->config.intf[intf].priv;
    if (!usb_class) {
        return 0;
    }
    usb_class->connected = 0u;
    if (usb_class->bulkin) {
        usbh_kill_urb(&usb_class->bulkin_urb);
    }
    if (usb_class->bulkout) {
        usbh_kill_urb(&usb_class->bulkout_urb);
    }
    dummy_device_unregister(usb_class);
    hport->config.intf[intf].priv = RT_NULL;
    dummy_class_release(usb_class);
    return 0;
}

static const struct usbh_class_driver g_dummy_class_driver = {
    .driver_name = "dummy_fibre",
    .connect = dummy_class_connect,
    .disconnect = dummy_class_disconnect,
};

CLASS_INFO_DEFINE const struct usbh_class_info g_dummy_class_info = {
    .match_flags = USB_CLASS_MATCH_VENDOR | USB_CLASS_MATCH_PRODUCT |
                   USB_CLASS_MATCH_INTF_CLASS |
                   USB_CLASS_MATCH_INTF_SUBCLASS,
    .class = DUMMY_USB_CLASS,
    .subclass = DUMMY_USB_SUBCLASS,
    .protocol = 0u,
    .vid = DUMMY_USB_VID,
    .pid = DUMMY_USB_PID,
    .class_driver = &g_dummy_class_driver,
};
