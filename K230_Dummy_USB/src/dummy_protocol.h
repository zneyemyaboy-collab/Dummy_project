#ifndef DUMMY_PROTOCOL_H
#define DUMMY_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dummy_transport.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DUMMY_ENDPOINT_JSON 0u
#define DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER 305u
#define DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT 306u
#define DUMMY_ENDPOINT_RGB_MODE_TRIGGER 307u
#define DUMMY_ENDPOINT_RGB_MODE_ARGUMENT 308u
#define DUMMY_REFERENCE_JSON_CRC 0xD9E9u
#define DUMMY_PROTOCOL_VERSION 1u
#define DUMMY_MAX_USB_PACKET 64u
#define DUMMY_MAX_RESPONSE_PAYLOAD (DUMMY_MAX_USB_PACKET - 2u)
#define DUMMY_MAX_JSON_SIZE 65536u

typedef struct dummy_protocol {
    dummy_transport_t *transport;
    uint16_t sequence_counter;
    uint16_t interface_json_crc;
    uint32_t timeout_ms;
    bool descriptor_verified;
    bool static_fallback_active;
} dummy_protocol_t;

void dummy_protocol_init(dummy_protocol_t *protocol,
                         dummy_transport_t *transport,
                         uint32_t timeout_ms);
uint16_t dummy_crc16(uint16_t initial, const uint8_t *data, size_t length);
bool dummy_endpoint_is_allowed(uint16_t endpoint);
void dummy_put_u32_le(uint8_t output[4], uint32_t value);

int dummy_protocol_build_request(dummy_protocol_t *protocol,
                                 uint16_t endpoint,
                                 const uint8_t *payload,
                                 size_t payload_length,
                                 uint16_t expected_response_length,
                                 uint8_t *packet,
                                 size_t packet_capacity,
                                 size_t *packet_length,
                                 uint16_t *sequence);

int dummy_protocol_call(dummy_protocol_t *protocol, uint16_t endpoint,
                        const uint8_t *payload, size_t payload_length,
                        uint16_t expected_response_length,
                        uint8_t *response, size_t response_capacity,
                        size_t *response_length);

int dummy_protocol_read_and_verify_descriptor(dummy_protocol_t *protocol,
                                              char **json_out,
                                              size_t *json_length_out);
int dummy_protocol_enable_static_fallback(dummy_protocol_t *protocol);
int dummy_protocol_verify_rgb_schema(const char *json, size_t json_length);
void dummy_hex_dump(const char *prefix, const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif

#endif
