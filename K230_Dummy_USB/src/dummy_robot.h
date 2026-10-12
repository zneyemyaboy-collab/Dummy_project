#ifndef DUMMY_ROBOT_H
#define DUMMY_ROBOT_H

#include <stdbool.h>
#include <stdint.h>

#include "dummy_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct dummy_robot {
    dummy_protocol_t *protocol;
} dummy_robot_t;

void dummy_robot_init(dummy_robot_t *robot, dummy_protocol_t *protocol);
int dummy_robot_rgb_enable(dummy_robot_t *robot, bool enable);
int dummy_robot_rgb_mode(dummy_robot_t *robot, uint32_t mode);

#ifdef __cplusplus
}
#endif

#endif
