#pragma once
#include "bcan_controller.hpp"
namespace bc_ref {
extern bcan::Axis node;
extern volatile uint32_t rejected;
bool send(const bcan::Frame& packet);
void tick(bool awake);
void disable();
void rx(uint32_t id,bool ext,bool remote,uint32_t dlc,const uint8_t* data);
}
