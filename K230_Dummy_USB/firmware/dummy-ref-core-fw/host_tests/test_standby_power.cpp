// g++ -std=c++17 host_tests/test_standby_power.cpp -o test_standby_power
#include "../Robot/instances/standby_power.h"
#include <cassert>
#include <cstdio>

int main() {
    using P = StandbyPower;
    P p;
    assert(p.status() == P::Awake);
    for (int mask = 1; mask < 8; ++mask) {
        assert(p.command(1, mask & 1, mask & 2, mask & 4) == P::Denied);
        assert(!p.requested && p.status() == P::Awake);
    }
    for (int bad = 2; bad < 256; ++bad)
        assert(p.command(bad, false, false, false) == P::Denied);
    for (int cycle = 0; cycle < 3; ++cycle) {
        assert(p.command(1, false, false, false) == P::Pending);
        assert(!p.idleSeen);
        for (int mask = 0; mask < 8; ++mask) {
            p.oledOff = mask & 1;
            p.rgbOff = mask & 2;
            p.idleSeen = mask & 4;
            assert(p.status() == (mask == 7 ? P::Sleeping : P::Pending));
        }
        assert(p.command(1, false, false, false) == P::Sleeping);
        assert(p.command(0, false, false, false) == P::Pending);
        assert(!p.requested && !p.idleSeen);
        p.rgbOff = false;
        assert(p.status() == P::Pending);
        p.oledOff = false;
        assert(p.status() == P::Awake);
    }
    std::puts("PASS power interlocks, three acknowledgements, repeated sleep/wake");
}
