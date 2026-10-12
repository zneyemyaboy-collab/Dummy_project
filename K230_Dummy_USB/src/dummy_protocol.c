#include "dummy_protocol.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FIBRE_CRC16_POLYNOMIAL 0x3D65u
#define FIBRE_ACK_FLAG 0x8000u
#define FIBRE_SEQUENCE_MARKER 0x0080u

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void put_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xffu);
    data[1] = (uint8_t)((value >> 8) & 0xffu);
}

void dummy_put_u32_le(uint8_t output[4], uint32_t value)
{
    output[0] = (uint8_t)(value & 0xffu);
    output[1] = (uint8_t)((value >> 8) & 0xffu);
    output[2] = (uint8_t)((value >> 16) & 0xffu);
    output[3] = (uint8_t)((value >> 24) & 0xffu);
}

void dummy_protocol_init(dummy_protocol_t *protocol,
                         dummy_transport_t *transport,
                         uint32_t timeout_ms)
{
    if (!protocol) {
        return;
    }
    memset(protocol, 0, sizeof(*protocol));
    protocol->transport = transport;
    protocol->timeout_ms = timeout_ms;
}

static uint16_t crc16_byte(uint16_t remainder, uint8_t value)
{
    remainder ^= (uint16_t)value << 8;
    for (unsigned bit = 0; bit < 8u; ++bit) {
        if (remainder & 0x8000u) {
            remainder = (uint16_t)((remainder << 1) ^ FIBRE_CRC16_POLYNOMIAL);
        } else {
            remainder = (uint16_t)(remainder << 1);
        }
    }
    return remainder;
}

uint16_t dummy_crc16(uint16_t initial, const uint8_t *data, size_t length)
{
    uint16_t remainder = initial;
    if (!data && length != 0u) {
        return 0u;
    }
    for (size_t i = 0; i < length; ++i) {
        remainder = crc16_byte(remainder, data[i]);
    }
    return remainder;
}

bool dummy_endpoint_is_allowed(uint16_t endpoint)
{
    return endpoint == DUMMY_ENDPOINT_JSON ||
           endpoint == DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER ||
           endpoint == DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT ||
           endpoint == DUMMY_ENDPOINT_RGB_MODE_TRIGGER ||
           endpoint == DUMMY_ENDPOINT_RGB_MODE_ARGUMENT;
}

void dummy_hex_dump(const char *prefix, const uint8_t *data, size_t length)
{
    printf("%s", prefix ? prefix : "HEX:");
    for (size_t i = 0; i < length; ++i) {
        printf("%s%02X", i == 0u ? " " : " ", data[i]);
    }
    printf("\n");
}

int dummy_protocol_build_request(dummy_protocol_t *protocol,
                                 uint16_t endpoint,
                                 const uint8_t *payload,
                                 size_t payload_length,
                                 uint16_t expected_response_length,
                                 uint8_t *packet,
                                 size_t packet_capacity,
                                 size_t *packet_length,
                                 uint16_t *sequence)
{
    uint16_t seq;
    uint16_t trailer;
    size_t required = 6u + payload_length + 2u;

    if (!protocol || !packet || !packet_length || !sequence ||
        (!payload && payload_length != 0u) || payload_length >= 128u ||
        required > packet_capacity || required > DUMMY_MAX_USB_PACKET) {
        return DUMMY_ERR_ARGUMENT;
    }
    if (!dummy_endpoint_is_allowed(endpoint)) {
        fprintf(stderr, "[SAFETY] blocked endpoint=%u\n", endpoint);
        return DUMMY_ERR_SAFETY;
    }
    if (endpoint != DUMMY_ENDPOINT_JSON && !protocol->descriptor_verified) {
        fprintf(stderr, "[SAFETY] RGB descriptor has not been verified\n");
        return DUMMY_ERR_SAFETY;
    }

    protocol->sequence_counter =
        (uint16_t)((protocol->sequence_counter + 1u) & 0x7fffu);
    seq = (uint16_t)(protocol->sequence_counter | FIBRE_SEQUENCE_MARKER);
    trailer = endpoint == DUMMY_ENDPOINT_JSON
                  ? DUMMY_PROTOCOL_VERSION
                  : protocol->interface_json_crc;

    put_u16_le(packet, seq);
    put_u16_le(packet + 2, (uint16_t)(endpoint | FIBRE_ACK_FLAG));
    put_u16_le(packet + 4, expected_response_length);
    if (payload_length != 0u) {
        memcpy(packet + 6, payload, payload_length);
    }
    put_u16_le(packet + 6 + payload_length, trailer);
    *packet_length = required;
    *sequence = seq;
    return DUMMY_OK;
}

int dummy_protocol_call(dummy_protocol_t *protocol, uint16_t endpoint,
                        const uint8_t *payload, size_t payload_length,
                        uint16_t expected_response_length,
                        uint8_t *response, size_t response_capacity,
                        size_t *response_length)
{
    uint8_t tx[DUMMY_MAX_USB_PACKET];
    uint8_t rx[DUMMY_MAX_USB_PACKET];
    size_t tx_length = 0;
    size_t rx_length = 0;
    uint16_t sequence = 0;
    int rc;

    if (!protocol || !protocol->transport || !response_length) {
        return DUMMY_ERR_ARGUMENT;
    }
    *response_length = 0u;
    rc = dummy_protocol_build_request(protocol, endpoint, payload,
                                      payload_length,
                                      expected_response_length, tx,
                                      sizeof(tx), &tx_length, &sequence);
    if (rc != DUMMY_OK) {
        return rc;
    }
    dummy_hex_dump("TX HEX:", tx, tx_length);
    rc = dummy_transport_send(protocol->transport, tx, tx_length,
                              protocol->timeout_ms);
    if (rc != DUMMY_OK) {
        return rc;
    }
    rc = dummy_transport_receive(protocol->transport, rx, sizeof(rx),
                                 &rx_length, protocol->timeout_ms);
    if (rc != DUMMY_OK) {
        return rc;
    }
    dummy_hex_dump("RX HEX:", rx, rx_length);
    if (rx_length < 2u) {
        return DUMMY_ERR_PROTOCOL;
    }
    if (read_u16_le(rx) != (uint16_t)(sequence | FIBRE_ACK_FLAG)) {
        fprintf(stderr, "[ERROR] ACK sequence mismatch\n");
        return DUMMY_ERR_ACK;
    }
    if (rx_length - 2u > response_capacity) {
        return DUMMY_ERR_PROTOCOL;
    }
    if (rx_length > 2u && response) {
        memcpy(response, rx + 2, rx_length - 2u);
    }
    *response_length = rx_length - 2u;
    return DUMMY_OK;
}

static const char *find_limited(const char *start, const char *end,
                                const char *needle)
{
    size_t needle_length = strlen(needle);
    if (needle_length == 0u) {
        return start;
    }
    for (const char *p = start; p + needle_length <= end; ++p) {
        if (memcmp(p, needle, needle_length) == 0) {
            return p;
        }
    }
    return NULL;
}

static const char *matching_object_end(const char *start, const char *limit)
{
    int depth = 0;
    int in_string = 0;
    int escaped = 0;
    for (const char *p = start; p < limit; ++p) {
        char c = *p;
        if (in_string) {
            if (escaped) {
                escaped = 0;
            } else if (c == '\\') {
                escaped = 1;
            } else if (c == '"') {
                in_string = 0;
            }
            continue;
        }
        if (c == '"') {
            in_string = 1;
        } else if (c == '{') {
            ++depth;
        } else if (c == '}') {
            --depth;
            if (depth == 0) {
                return p + 1;
            }
        }
    }
    return NULL;
}

static int parse_uint_after(const char *start, const char *end,
                            const char *key, uint16_t *value)
{
    const char *p = find_limited(start, end, key);
    unsigned long parsed = 0;
    if (!p) {
        return DUMMY_ERR_SCHEMA;
    }
    p += strlen(key);
    if (p >= end || !isdigit((unsigned char)*p)) {
        return DUMMY_ERR_SCHEMA;
    }
    while (p < end && isdigit((unsigned char)*p)) {
        parsed = parsed * 10u + (unsigned long)(*p - '0');
        if (parsed > 0xffffu) {
            return DUMMY_ERR_SCHEMA;
        }
        ++p;
    }
    *value = (uint16_t)parsed;
    return DUMMY_OK;
}

static int verify_function(const char *json, const char *limit,
                           const char *function_name,
                           uint16_t expected_function_id,
                           const char *argument_name,
                           uint16_t expected_argument_id,
                           const char *argument_type)
{
    char name_pattern[80];
    char argument_pattern[80];
    char type_pattern[64];
    const char *name;
    const char *object_start;
    const char *object_end;
    const char *inputs;
    const char *inputs_end;
    const char *argument;
    uint16_t function_id = 0;
    uint16_t argument_id = 0;

    snprintf(name_pattern, sizeof(name_pattern), "\"name\":\"%s\"",
             function_name);
    snprintf(argument_pattern, sizeof(argument_pattern), "\"name\":\"%s\"",
             argument_name);
    snprintf(type_pattern, sizeof(type_pattern), "\"type\":\"%s\"",
             argument_type);
    name = find_limited(json, limit, name_pattern);
    if (!name) {
        return DUMMY_ERR_SCHEMA;
    }
    object_start = name;
    while (object_start > json && object_start[-1] != '{') {
        --object_start;
    }
    if (object_start == json || object_start[-1] != '{') {
        return DUMMY_ERR_SCHEMA;
    }
    --object_start;
    object_end = matching_object_end(object_start, limit);
    if (!object_end || !find_limited(name, object_end,
                                     "\"type\":\"function\"")) {
        return DUMMY_ERR_SCHEMA;
    }
    if (parse_uint_after(name, object_end, "\"id\":", &function_id) !=
            DUMMY_OK ||
        function_id != expected_function_id) {
        return DUMMY_ERR_SCHEMA;
    }
    inputs = find_limited(name, object_end, "\"inputs\":[");
    if (!inputs) {
        return DUMMY_ERR_SCHEMA;
    }
    inputs_end = find_limited(inputs, object_end, "],\"outputs\":[");
    if (!inputs_end) {
        return DUMMY_ERR_SCHEMA;
    }
    argument = find_limited(inputs, inputs_end, argument_pattern);
    if (!argument || !find_limited(argument, inputs_end, type_pattern)) {
        return DUMMY_ERR_SCHEMA;
    }
    if (parse_uint_after(argument, inputs_end, "\"id\":", &argument_id) !=
            DUMMY_OK ||
        argument_id != expected_argument_id) {
        return DUMMY_ERR_SCHEMA;
    }
    return DUMMY_OK;
}

int dummy_protocol_verify_rgb_schema(const char *json, size_t json_length)
{
    const char *limit;
    if (!json || json_length == 0u) {
        return DUMMY_ERR_ARGUMENT;
    }
    limit = json + json_length;
    if (!find_limited(json, limit, "\"name\":\"robot\"")) {
        return DUMMY_ERR_SCHEMA;
    }
    if (verify_function(json, limit, "set_rgb_enable",
                        DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER, "enable",
                        DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT, "bool") !=
        DUMMY_OK) {
        return DUMMY_ERR_SCHEMA;
    }
    if (verify_function(json, limit, "set_rgb_mode",
                        DUMMY_ENDPOINT_RGB_MODE_TRIGGER, "mode",
                        DUMMY_ENDPOINT_RGB_MODE_ARGUMENT, "uint32") !=
        DUMMY_OK) {
        return DUMMY_ERR_SCHEMA;
    }
    return DUMMY_OK;
}

int dummy_protocol_read_and_verify_descriptor(dummy_protocol_t *protocol,
                                              char **json_out,
                                              size_t *json_length_out)
{
    char *json;
    size_t total = 0u;
    int rc;

    if (!protocol || !json_out || !json_length_out) {
        return DUMMY_ERR_ARGUMENT;
    }
    *json_out = NULL;
    *json_length_out = 0u;
    printf("[PROTO] reading endpoint 0\n");
    json = (char *)malloc(DUMMY_MAX_JSON_SIZE + 1u);
    if (!json) {
        return DUMMY_ERR_NOMEM;
    }

    for (;;) {
        uint8_t offset[4];
        uint8_t chunk[DUMMY_MAX_USB_PACKET];
        size_t chunk_length = 0u;
        dummy_put_u32_le(offset, (uint32_t)total);
        rc = dummy_protocol_call(protocol, DUMMY_ENDPOINT_JSON, offset,
                                 sizeof(offset), DUMMY_MAX_RESPONSE_PAYLOAD,
                                 chunk, sizeof(chunk), &chunk_length);
        if (rc != DUMMY_OK) {
            free(json);
            return rc;
        }
        if (chunk_length == 0u) {
            break;
        }
        if (total + chunk_length > DUMMY_MAX_JSON_SIZE) {
            free(json);
            return DUMMY_ERR_PROTOCOL;
        }
        memcpy(json + total, chunk, chunk_length);
        total += chunk_length;
    }
    json[total] = '\0';
    protocol->interface_json_crc = dummy_crc16(
        DUMMY_PROTOCOL_VERSION, (const uint8_t *)json, total);
    printf("[PROTO] JSON length=%zu\n", total);
    printf("[PROTO] JSON CRC=0x%04X\n", protocol->interface_json_crc);
    if (protocol->interface_json_crc != DUMMY_REFERENCE_JSON_CRC) {
        fprintf(stderr,
                "[WARN] JSON CRC differs from source-derived reference "
                "0x%04X; dynamic CRC will be used\n",
                DUMMY_REFERENCE_JSON_CRC);
    }
    rc = dummy_protocol_verify_rgb_schema(json, total);
    if (rc != DUMMY_OK) {
        fprintf(stderr, "[ERROR] endpoint mismatch\n");
        free(json);
        return rc;
    }
    protocol->descriptor_verified = true;
    protocol->static_fallback_active = false;
    printf("[PROTO] RGB endpoints verified\n");
    *json_out = json;
    *json_length_out = total;
    return DUMMY_OK;
}

int dummy_protocol_enable_static_fallback(dummy_protocol_t *protocol)
{
    if (!protocol) {
        return DUMMY_ERR_ARGUMENT;
    }
    protocol->interface_json_crc = DUMMY_REFERENCE_JSON_CRC;
    protocol->descriptor_verified = true;
    protocol->static_fallback_active = true;
    fprintf(stderr,
            "[WARN] STATIC CRC FALLBACK ACTIVE: live endpoint descriptor was "
            "not verified\n");
    return DUMMY_OK;
}
