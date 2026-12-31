#pragma once
#include <cstdint>

// Never enable or disable a motor here. Motor power and the RGB ring must be
// off before requesting sleep. Only return Sleeping after all three acks.
struct StandbyPower {
    enum : uint8_t { Awake = 0, Sleeping = 1, Pending = 2, Denied = 255 };
    volatile bool requested = false;
    volatile bool oledOff = false;
    volatile bool rgbOff = false;
    volatile bool idleSeen = false;

    uint8_t status() const {
        if (requested)
            return oledOff && rgbOff && idleSeen ? Sleeping : Pending;
        return oledOff || rgbOff ? Pending : Awake;
    }

    uint8_t command(uint8_t op, bool enabled, bool rgb, bool busy) {
        if (op != Awake && op != Sleeping)
            return Denied;
        if (op == Sleeping && (enabled || rgb || busy))
            return Denied;
        if (requested != (op == Sleeping)) {
            idleSeen = false;
            requested = op == Sleeping;
        }
        return status();
    }
};
