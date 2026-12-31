#pragma once
#include "gv5_wire.hpp"
namespace gv5ref {
// RX in CAN1 callback, reads under short interrupt mask. No GPIO, no automatic arm heartbeat.
extern gv5::Receive inbox;
bool try_send(const uint8_t *bytes);
void disable();
void age();
}
