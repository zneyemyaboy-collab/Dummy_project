#ifndef DUMMY_TRANSPORT_H
#define DUMMY_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    DUMMY_OK = 0,
    DUMMY_ERR_ARGUMENT = -1,
    DUMMY_ERR_NOT_FOUND = -2,
    DUMMY_ERR_INTERFACE = -3,
    DUMMY_ERR_IO = -4,
    DUMMY_ERR_TIMEOUT = -5,
    DUMMY_ERR_DISCONNECTED = -6,
    DUMMY_ERR_PROTOCOL = -7,
    DUMMY_ERR_SAFETY = -8,
    DUMMY_ERR_NOMEM = -9,
    DUMMY_ERR_ACK = -10,
    DUMMY_ERR_SCHEMA = -11,
    DUMMY_ERR_CRC = -12
};

typedef struct dummy_transport_ops {
    int (*send_packet)(void *context, const uint8_t *data, size_t length,
                       uint32_t timeout_ms);
    int (*receive_packet)(void *context, uint8_t *data, size_t capacity,
                          size_t *length, uint32_t timeout_ms);
    void (*close)(void *context);
} dummy_transport_ops_t;

typedef struct dummy_transport {
    void *context;
    const dummy_transport_ops_t *ops;
} dummy_transport_t;

int dummy_transport_send(dummy_transport_t *transport, const uint8_t *data,
                         size_t length, uint32_t timeout_ms);
int dummy_transport_receive(dummy_transport_t *transport, uint8_t *data,
                            size_t capacity, size_t *length,
                            uint32_t timeout_ms);
void dummy_transport_close(dummy_transport_t *transport);
const char *dummy_status_string(int status);

#ifdef __cplusplus
}
#endif

#endif
