#include "dummy_robot.h"

#include <stdio.h>

void dummy_robot_init(dummy_robot_t *robot, dummy_protocol_t *protocol)
{
    if (robot) {
        robot->protocol = protocol;
    }
}

static int call_without_payload(dummy_protocol_t *protocol, uint16_t endpoint)
{
    size_t response_length = 0u;
    return dummy_protocol_call(protocol, endpoint, NULL, 0u, 0u, NULL, 0u,
                               &response_length);
}

int dummy_robot_rgb_enable(dummy_robot_t *robot, bool enable)
{
    uint8_t value = enable ? 1u : 0u;
    size_t response_length = 0u;
    int rc;
    if (!robot || !robot->protocol) {
        return DUMMY_ERR_ARGUMENT;
    }
    printf("[RGB] set enable=%u\n", value);
    rc = dummy_protocol_call(robot->protocol,
                             DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT, &value,
                             sizeof(value), 0u, NULL, 0u, &response_length);
    if (rc != DUMMY_OK) {
        return rc;
    }
    return call_without_payload(robot->protocol,
                                DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER);
}

int dummy_robot_rgb_mode(dummy_robot_t *robot, uint32_t mode)
{
    uint8_t value[4];
    size_t response_length = 0u;
    int rc;
    if (!robot || !robot->protocol) {
        return DUMMY_ERR_ARGUMENT;
    }
    if (mode > 5u) {
        return DUMMY_ERR_ARGUMENT;
    }
    printf("[RGB] set mode=%u\n", mode);
    dummy_put_u32_le(value, mode);
    rc = dummy_protocol_call(robot->protocol,
                             DUMMY_ENDPOINT_RGB_MODE_ARGUMENT, value,
                             sizeof(value), 0u, NULL, 0u, &response_length);
    if (rc != DUMMY_OK) {
        return rc;
    }
    return call_without_payload(robot->protocol,
                                DUMMY_ENDPOINT_RGB_MODE_TRIGGER);
}
