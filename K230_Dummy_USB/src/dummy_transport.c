#include "dummy_transport.h"

int dummy_transport_send(dummy_transport_t *transport, const uint8_t *data,
                         size_t length, uint32_t timeout_ms)
{
    if (!transport || !transport->ops || !transport->ops->send_packet ||
        (!data && length != 0)) {
        return DUMMY_ERR_ARGUMENT;
    }
    return transport->ops->send_packet(transport->context, data, length,
                                       timeout_ms);
}

int dummy_transport_receive(dummy_transport_t *transport, uint8_t *data,
                            size_t capacity, size_t *length,
                            uint32_t timeout_ms)
{
    if (!transport || !transport->ops || !transport->ops->receive_packet ||
        !data || !length || capacity == 0) {
        return DUMMY_ERR_ARGUMENT;
    }
    return transport->ops->receive_packet(transport->context, data, capacity,
                                          length, timeout_ms);
}

void dummy_transport_close(dummy_transport_t *transport)
{
    if (!transport) {
        return;
    }
    if (transport->ops && transport->ops->close) {
        transport->ops->close(transport->context);
    }
    transport->context = NULL;
    transport->ops = NULL;
}

const char *dummy_status_string(int status)
{
    switch (status) {
    case DUMMY_OK: return "ok";
    case DUMMY_ERR_ARGUMENT: return "invalid argument";
    case DUMMY_ERR_NOT_FOUND: return "Dummy not found";
    case DUMMY_ERR_INTERFACE: return "interface 2 not found";
    case DUMMY_ERR_IO: return "USB I/O error";
    case DUMMY_ERR_TIMEOUT: return "response timeout";
    case DUMMY_ERR_DISCONNECTED: return "Dummy disconnected";
    case DUMMY_ERR_PROTOCOL: return "protocol error";
    case DUMMY_ERR_SAFETY: return "endpoint blocked by safety policy";
    case DUMMY_ERR_NOMEM: return "out of memory";
    case DUMMY_ERR_ACK: return "ACK sequence mismatch";
    case DUMMY_ERR_SCHEMA: return "RGB endpoint schema mismatch";
    case DUMMY_ERR_CRC: return "JSON CRC mismatch";
    default: return "unknown error";
    }
}
