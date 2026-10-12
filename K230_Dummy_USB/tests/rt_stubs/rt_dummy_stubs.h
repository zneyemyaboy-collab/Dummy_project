#ifndef RT_DUMMY_STUBS_H
#define RT_DUMMY_STUBS_H

#include <stddef.h>
#include <stdint.h>

#define RT_NULL ((void *)0)
#define RT_EOK 0
#define RT_WAITING_FOREVER (-1)
#define RT_IPC_FLAG_FIFO 0
#define RT_Device_Class_Char 1
#define RT_DEVICE_FLAG_RDWR 3
#define CONFIG_USBHOST_MAX_INTERFACES 8
#define CONFIG_USBHOST_DEV_NAMELEN 32

#define USB_ERR_NOMEM 1
#define USB_ERR_INVAL 2
#define USB_ERR_TIMEOUT 14
#define USB_ENDPOINT_TYPE_BULK 2
#define USB_CLASS_MATCH_VENDOR 0x0001
#define USB_CLASS_MATCH_PRODUCT 0x0002
#define USB_CLASS_MATCH_INTF_CLASS 0x0004
#define USB_CLASS_MATCH_INTF_SUBCLASS 0x0008
#define CLASS_INFO_DEFINE

#define USB_GET_ENDPOINT_TYPE(value) ((value) & 0x03u)
#define USB_GET_MAXPACKETSIZE(value) ((value) & 0x07ffu)
#define USBH_EP_INIT(target, descriptor) ((target) = (descriptor))
#define rt_container_of(pointer, type, member) \
    ((type *)((char *)(pointer) - offsetof(type, member)))

struct rt_mutex {
    int placeholder;
};

struct dfs_fnode {
    void *data;
};

struct dfs_fd {
    struct dfs_fnode *fnode;
};

struct dfs_file_ops {
    int (*open)(struct dfs_fd *file);
    int (*close)(struct dfs_fd *file);
    int (*ioctl)(struct dfs_fd *file, int command, void *argument);
    int (*read)(struct dfs_fd *file, void *buffer, size_t count);
    int (*write)(struct dfs_fd *file, const void *buffer, size_t count);
};

struct rt_device {
    int type;
    void *user_data;
    const struct dfs_file_ops *fops;
};

struct usb_endpoint_descriptor {
    uint8_t bEndpointAddress;
    uint8_t bmAttributes;
    uint16_t wMaxPacketSize;
};

struct usb_interface_descriptor {
    uint8_t bInterfaceNumber;
    uint8_t bInterfaceClass;
    uint8_t bInterfaceSubClass;
    uint8_t bNumEndpoints;
};

struct usbh_endpoint {
    struct usb_endpoint_descriptor ep_desc;
};

struct usbh_interface_altsetting {
    struct usb_interface_descriptor intf_desc;
    struct usbh_endpoint ep[8];
};

struct usbh_interface {
    struct usbh_interface_altsetting altsetting[1];
    void *priv;
    char devname[CONFIG_USBHOST_DEV_NAMELEN];
};

struct usbh_configuration {
    struct usbh_interface intf[CONFIG_USBHOST_MAX_INTERFACES];
};

struct usbh_hubport {
    struct usbh_configuration config;
};

struct usbh_urb {
    uint32_t actual_length;
};

struct usbh_class_driver {
    const char *driver_name;
    int (*connect)(struct usbh_hubport *hport, uint8_t intf);
    int (*disconnect)(struct usbh_hubport *hport, uint8_t intf);
};

struct usbh_class_info {
    uint16_t match_flags;
    uint8_t class;
    uint8_t subclass;
    uint8_t protocol;
    uint16_t vid;
    uint16_t pid;
    const struct usbh_class_driver *class_driver;
};

int rt_mutex_init(struct rt_mutex *mutex, const char *name, int flag);
int rt_mutex_take(struct rt_mutex *mutex, int timeout);
int rt_mutex_release(struct rt_mutex *mutex);
int rt_mutex_detach(struct rt_mutex *mutex);
int rt_tick_from_millisecond(int milliseconds);
int rt_device_register(struct rt_device *device, const char *name, int flags);
int rt_device_unregister(struct rt_device *device);
int rt_kprintf(const char *format, ...);
void rt_hw_cpu_dcache_invalidate(void *address, size_t size);
void rt_hw_cpu_dcache_clean(void *address, size_t size);
void usbh_bulk_urb_fill(struct usbh_urb *urb, struct usbh_hubport *hport,
                        struct usb_endpoint_descriptor *endpoint,
                        uint8_t *buffer, uint32_t length, uint32_t timeout,
                        void *callback, void *argument);
int usbh_submit_urb(struct usbh_urb *urb);
int usbh_kill_urb(struct usbh_urb *urb);

#endif
