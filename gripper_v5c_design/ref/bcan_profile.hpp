#pragma once
#include "bcan_controller.hpp"
namespace bc_profile {
// Only the commissioning tool can generate a measurement-specific version in the isolated tree.
constexpr bcan::Profile p{};
constexpr bool writes=false;
}
