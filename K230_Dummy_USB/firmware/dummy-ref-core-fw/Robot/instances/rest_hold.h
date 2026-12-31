#pragma once

#include <cstdint>
#include <cstring>

namespace rest_hold {

// RelWithDebInfo uses -Ofast. Check the IEEE-754 exponent directly so a
// corrupted input is not silently converted into an apparently valid cap.
inline bool finite32(float value)
{
    static_assert(sizeof(float) == sizeof(uint32_t), "32-bit float required");
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}

// Called exactly on the clean transition from stream to Resting point hold.
// Speeds are motor rev/s, angles are joint degrees. Never move a target,
// raise a limit, substitute for invalid data or send any motor commands.
inline void limitSpeeds(const float (&reference)[6], const float (&rest)[6],
                        float (&speeds)[6])
{
    for (unsigned i = 0; i < 6; ++i)
    {
        if (!finite32(reference[i]) || !finite32(rest[i]) ||
            !finite32(speeds[i]) || !(speeds[i] > 0.0f))
            return;
        const float error = reference[i] - rest[i];
        if (error < -0.01f || error > 0.01f)
            return;
    }
    // Same ceilings as the power-on profile and ref_switch.check_target.
    // In particular, keep the direct-drive J6's much lower stream limit.
    for (unsigned i = 0; i < 6; ++i)
    {
        const float ceiling = i < 3 ? 0.5f : 1.5f;
        if (speeds[i] > ceiling)
            speeds[i] = ceiling;
    }
}

} // namespace rest_hold
