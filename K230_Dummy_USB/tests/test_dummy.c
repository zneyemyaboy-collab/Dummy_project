#include "dummy_protocol.h"
#include "dummy_robot.h"
#include "dummy_transport.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition)                                                        \
    do {                                                                        \
        if (!(condition)) {                                                     \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,          \
                    #condition);                                                \
            return 1;                                                           \
        }                                                                       \
    } while (0)

static const char VALID_DESCRIPTOR[] =
    "[{\"name\":\"\",\"id\":0,\"type\":\"json\",\"access\":\"r\"},"
    "{\"name\":\"robot\",\"type\":\"object\",\"members\":["
    "{\"name\":\"set_rgb_enable\",\"id\":305,\"type\":\"function\","
    "\"inputs\":[{\"name\":\"enable\",\"id\":306,\"type\":\"bool\","
    "\"access\":\"rw\"}],\"outputs\":[]},"
    "{\"name\":\"set_rgb_mode\",\"id\":307,\"type\":\"function\","
    "\"inputs\":[{\"name\":\"mode\",\"id\":308,\"type\":\"uint32\","
    "\"access\":\"rw\"}],\"outputs\":[]}]}]";

typedef enum mock_failure {
    MOCK_NORMAL,
    MOCK_TIMEOUT,
    MOCK_DISCONNECTED,
    MOCK_BAD_ACK
} mock_failure_t;

typedef struct mock_transport {
    const char *descriptor;
    size_t descriptor_length;
    uint8_t pending[DUMMY_MAX_USB_PACKET];
    size_t pending_length;
    uint8_t sent[32][DUMMY_MAX_USB_PACKET];
    size_t sent_length[32];
    size_t sent_count;
    mock_failure_t failure;
} mock_transport_t;

static uint16_t mock_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t mock_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static int mock_send(void *context, const uint8_t *data, size_t length,
                     uint32_t timeout_ms)
{
    mock_transport_t *mock = (mock_transport_t *)context;
    uint16_t sequence;
    uint16_t endpoint;
    size_t response_data_length = 0u;
    (void)timeout_ms;

    if (mock->failure == MOCK_DISCONNECTED) {
        return DUMMY_ERR_DISCONNECTED;
    }
    if (length < 8u || mock->sent_count >= 32u) {
        return DUMMY_ERR_IO;
    }
    memcpy(mock->sent[mock->sent_count], data, length);
    mock->sent_length[mock->sent_count] = length;
    ++mock->sent_count;

    sequence = mock_u16(data);
    endpoint = (uint16_t)(mock_u16(data + 2) & 0x7fffu);
    if (mock->failure == MOCK_BAD_ACK) {
        ++sequence;
    }
    mock->pending[0] = (uint8_t)((sequence | 0x8000u) & 0xffu);
    mock->pending[1] = (uint8_t)(((sequence | 0x8000u) >> 8) & 0xffu);

    if (endpoint == DUMMY_ENDPOINT_JSON) {
        uint32_t offset = mock_u32(data + 6);
        if (offset < mock->descriptor_length) {
            response_data_length = mock->descriptor_length - offset;
            if (response_data_length > 17u) {
                response_data_length = 17u;
            }
            memcpy(mock->pending + 2, mock->descriptor + offset,
                   response_data_length);
        }
    }
    mock->pending_length = 2u + response_data_length;
    return DUMMY_OK;
}

static int mock_receive(void *context, uint8_t *data, size_t capacity,
                        size_t *length, uint32_t timeout_ms)
{
    mock_transport_t *mock = (mock_transport_t *)context;
    (void)timeout_ms;
    if (mock->failure == MOCK_TIMEOUT) {
        return DUMMY_ERR_TIMEOUT;
    }
    if (mock->failure == MOCK_DISCONNECTED) {
        return DUMMY_ERR_DISCONNECTED;
    }
    if (mock->pending_length > capacity) {
        return DUMMY_ERR_IO;
    }
    memcpy(data, mock->pending, mock->pending_length);
    *length = mock->pending_length;
    return DUMMY_OK;
}

static void mock_close(void *context)
{
    (void)context;
}

static const dummy_transport_ops_t MOCK_OPS = {
    mock_send,
    mock_receive,
    mock_close
};

static void prepare_mock(mock_transport_t *mock, dummy_transport_t *transport)
{
    memset(mock, 0, sizeof(*mock));
    mock->descriptor = VALID_DESCRIPTOR;
    mock->descriptor_length = strlen(VALID_DESCRIPTOR);
    transport->context = mock;
    transport->ops = &MOCK_OPS;
}

static int test_packet_serialization(void)
{
    dummy_protocol_t protocol;
    uint8_t packet[64];
    uint8_t enabled = 1u;
    uint8_t expected_enable[] = {
        0x81, 0x00, 0x32, 0x81, 0x00, 0x00, 0x01, 0xE9, 0xD9
    };
    uint8_t expected_mode[] = {
        0x81, 0x00, 0x34, 0x81, 0x00, 0x00,
        0x78, 0x56, 0x34, 0x12, 0xE9, 0xD9
    };
    uint8_t expected_json[] = {
        0x81, 0x00, 0x00, 0x80, 0x3E, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x01, 0x00
    };
    uint8_t offset[4] = {0};
    uint8_t mode[4];
    size_t packet_length;
    uint16_t sequence;

    dummy_protocol_init(&protocol, NULL, 1000u);
    CHECK(dummy_protocol_enable_static_fallback(&protocol) == DUMMY_OK);
    CHECK(dummy_protocol_build_request(
              &protocol, DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT, &enabled, 1u,
              0u, packet, sizeof(packet), &packet_length, &sequence) ==
          DUMMY_OK);
    CHECK(packet_length == sizeof(expected_enable));
    CHECK(memcmp(packet, expected_enable, sizeof(expected_enable)) == 0);

    protocol.sequence_counter = 0u;
    dummy_put_u32_le(mode, 0x12345678u);
    CHECK(dummy_protocol_build_request(
              &protocol, DUMMY_ENDPOINT_RGB_MODE_ARGUMENT, mode, sizeof(mode),
              0u, packet, sizeof(packet), &packet_length, &sequence) ==
          DUMMY_OK);
    CHECK(packet_length == sizeof(expected_mode));
    CHECK(memcmp(packet, expected_mode, sizeof(expected_mode)) == 0);

    protocol.sequence_counter = 0u;
    protocol.descriptor_verified = false;
    CHECK(dummy_protocol_build_request(
              &protocol, DUMMY_ENDPOINT_JSON, offset, sizeof(offset),
              DUMMY_MAX_RESPONSE_PAYLOAD,
              packet, sizeof(packet), &packet_length, &sequence) == DUMMY_OK);
    CHECK(packet_length == sizeof(expected_json));
    CHECK(memcmp(packet, expected_json, sizeof(expected_json)) == 0);
    return 0;
}

static int test_crc_vector(void)
{
    static const uint8_t vector[] = "123456789";

    /* Independently checked against the bundled upstream fibre/protocol.py. */
    CHECK(dummy_crc16(1u, vector, sizeof(vector) - 1u) == 0xB0BCu);
    return 0;
}

static int test_safety_whitelist(void)
{
    dummy_protocol_t protocol;
    uint8_t packet[64];
    size_t packet_length;
    uint16_t sequence;
    dummy_protocol_init(&protocol, NULL, 1000u);
    CHECK(dummy_endpoint_is_allowed(DUMMY_ENDPOINT_JSON));
    CHECK(dummy_endpoint_is_allowed(DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER));
    CHECK(dummy_endpoint_is_allowed(DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT));
    CHECK(dummy_endpoint_is_allowed(DUMMY_ENDPOINT_RGB_MODE_TRIGGER));
    CHECK(dummy_endpoint_is_allowed(DUMMY_ENDPOINT_RGB_MODE_ARGUMENT));
    CHECK(dummy_protocol_enable_static_fallback(&protocol) == DUMMY_OK);
    CHECK(!dummy_endpoint_is_allowed(1u));
    CHECK(!dummy_endpoint_is_allowed(304u));
    CHECK(!dummy_endpoint_is_allowed(309u));
    CHECK(dummy_protocol_build_request(&protocol, 304u, NULL, 0u, 0u,
                                       packet, sizeof(packet), &packet_length,
                                       &sequence) == DUMMY_ERR_SAFETY);

    protocol.descriptor_verified = false;
    CHECK(dummy_protocol_build_request(
              &protocol, DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT, NULL, 0u, 0u,
              packet, sizeof(packet), &packet_length, &sequence) ==
          DUMMY_ERR_SAFETY);
    return 0;
}

static int test_descriptor_and_rgb_calls(void)
{
    mock_transport_t mock;
    dummy_transport_t transport;
    dummy_protocol_t protocol;
    dummy_robot_t robot;
    char *json = NULL;
    size_t json_length = 0u;
    size_t before;

    prepare_mock(&mock, &transport);
    dummy_protocol_init(&protocol, &transport, 1000u);
    CHECK(dummy_protocol_read_and_verify_descriptor(&protocol, &json,
                                                   &json_length) == DUMMY_OK);
    CHECK(json_length == strlen(VALID_DESCRIPTOR));
    CHECK(memcmp(json, VALID_DESCRIPTOR, json_length) == 0);
    CHECK(protocol.descriptor_verified);
    CHECK(!protocol.static_fallback_active);
    free(json);

    before = mock.sent_count;
    dummy_robot_init(&robot, &protocol);
    CHECK(dummy_robot_rgb_enable(&robot, true) == DUMMY_OK);
    CHECK(mock.sent_count == before + 2u);
    CHECK((mock_u16(mock.sent[before] + 2) & 0x7fffu) ==
          DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT);
    CHECK(mock.sent[before][6] == 1u);
    CHECK((mock_u16(mock.sent[before + 1u] + 2) & 0x7fffu) ==
          DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER);
    CHECK(mock_u16(mock.sent[before] + mock.sent_length[before] - 2u) ==
          protocol.interface_json_crc);

    before = mock.sent_count;
    CHECK(dummy_robot_rgb_enable(&robot, false) == DUMMY_OK);
    CHECK(mock.sent_count == before + 2u);
    CHECK(mock.sent[before][6] == 0u);

    before = mock.sent_count;
    CHECK(dummy_robot_rgb_mode(&robot, 5u) == DUMMY_OK);
    CHECK(mock.sent_count == before + 2u);
    CHECK((mock_u16(mock.sent[before] + 2) & 0x7fffu) ==
          DUMMY_ENDPOINT_RGB_MODE_ARGUMENT);
    CHECK(mock_u32(mock.sent[before] + 6) == 5u);
    CHECK((mock_u16(mock.sent[before + 1u] + 2) & 0x7fffu) ==
          DUMMY_ENDPOINT_RGB_MODE_TRIGGER);
    CHECK(dummy_robot_rgb_mode(&robot, 6u) == DUMMY_ERR_ARGUMENT);
    return 0;
}

static int test_schema_rejection(void)
{
    char invalid[sizeof(VALID_DESCRIPTOR)];
    char *id;
    memcpy(invalid, VALID_DESCRIPTOR, sizeof(VALID_DESCRIPTOR));
    id = strstr(invalid, "\"id\":308");
    CHECK(id != NULL);
    memcpy(id, "\"id\":309", strlen("\"id\":309"));
    CHECK(dummy_protocol_verify_rgb_schema(invalid, strlen(invalid)) ==
          DUMMY_ERR_SCHEMA);
    return 0;
}

static int test_transport_failures(void)
{
    mock_transport_t mock;
    dummy_transport_t transport;
    dummy_protocol_t protocol;
    size_t response_length = 0u;

    prepare_mock(&mock, &transport);
    dummy_protocol_init(&protocol, &transport, 10u);
    mock.failure = MOCK_TIMEOUT;
    CHECK(dummy_protocol_call(&protocol, DUMMY_ENDPOINT_JSON, NULL, 0u, 1u,
                              NULL, 0u, &response_length) ==
          DUMMY_ERR_TIMEOUT);

    prepare_mock(&mock, &transport);
    dummy_protocol_init(&protocol, &transport, 10u);
    mock.failure = MOCK_DISCONNECTED;
    CHECK(dummy_protocol_call(&protocol, DUMMY_ENDPOINT_JSON, NULL, 0u, 1u,
                              NULL, 0u, &response_length) ==
          DUMMY_ERR_DISCONNECTED);

    prepare_mock(&mock, &transport);
    dummy_protocol_init(&protocol, &transport, 10u);
    mock.failure = MOCK_BAD_ACK;
    CHECK(dummy_protocol_call(&protocol, DUMMY_ENDPOINT_JSON, NULL, 0u, 1u,
                              NULL, 0u, &response_length) == DUMMY_ERR_ACK);
    return 0;
}

int main(void)
{
    CHECK(test_crc_vector() == 0);
    CHECK(test_packet_serialization() == 0);
    CHECK(test_safety_whitelist() == 0);
    CHECK(test_descriptor_and_rgb_calls() == 0);
    CHECK(test_schema_rejection() == 0);
    CHECK(test_transport_failures() == 0);
    printf("PASS: all offline protocol and safety tests\n");
    return 0;
}
