#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
// Decode only. A valid command is NOT permission to energize either motor.
namespace hand7 {
enum class Kind : uint8_t { Unknown, Limit, Angle };
struct Request { Kind kind; float value; };
inline Request parse(uint32_t id, bool extended, bool remote, uint8_t dlc, const uint8_t* data) {
    const Request bad{Kind::Unknown, 0.0f};
    if (!data || extended || remote || dlc != 8 || (id != 0x381 && id != 0x382)) return bad;
    const uint32_t word = uint32_t(data[0]) | (uint32_t(data[1])<<8)
        | (uint32_t(data[2])<<16) | (uint32_t(data[3])<<24);
    static_assert(sizeof(float)==4, "float32 required");
    float value;
    memcpy(&value, &word, sizeof(value));
    const bool limit = (id == 0x381);
    if (!isfinite(value) || value < 0.0f || value > (limit ? 1.0f : 30.0f)) return bad;
    return {limit ? Kind::Limit : Kind::Angle, value};
}
}
