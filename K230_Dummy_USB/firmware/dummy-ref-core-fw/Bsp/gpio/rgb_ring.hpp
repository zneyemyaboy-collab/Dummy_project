#pragma once
#include <cstdint>

// Preserve the original effect IDs. 6 is the existing ALLOff sentinel.
class RGB {
public:
    enum Rgb_style_t : uint32_t { RAINBOW=0, FADE, BLINK, ALLRed, ALLGreen, ALLBlue, ALLOff, ALLWhite };
    static constexpr unsigned count = 12;
    static constexpr unsigned resetSlots = 64;
    static constexpr unsigned slots = 24*count + resetSlots;

    explicit RGB(uint8_t = 0) {}
    bool Run(Rgb_style_t mode);
    void Interrupt(uint8_t flag) { done = flag; }
    void Set_Brightness(uint32_t percent) {
        if (percent <= 100) brightness = percent;
    }

    // Fill a complete GRB strip before starting DMA. Off always sends 12 black pixels.
    void render(Rgb_style_t mode) {
        if (mode != previous) { step = 0; previous = mode; }
        unsigned idx=0;
        for (unsigned j=0;j<count;++j) {
            unsigned r=0,g=0,b=0;
            switch(mode) {
            case RAINBOW: {
                const unsigned h=(j+step)%12, k=h%4;
                const unsigned lo=k*255/4, hi=(4-k)*255/4;
                if (h<4) { r=hi; g=lo; }
                else if (h<8) { g=hi; b=lo; }
                else { b=hi; r=lo; }
                break;
            }
            case FADE: r=g=b=step*255/35; break;
            case BLINK: r=g=b=(step>=46 && step<54) ? 255 : 0; break;
            case ALLRed: r=100; break;
            case ALLGreen: g=100; break;
            case ALLBlue: b=100; break;
            case ALLWhite: r=g=b=255; break;
            case ALLOff: default: break;
            }
            const uint32_t grb=(scaled(g)<<16)|(scaled(r)<<8)|scaled(b);
            for(int bit=23;bit>=0;--bit) pwm[idx++]=(grb & (1u<<bit)) ? 70u : 30u;
        }
        while(idx<slots) pwm[idx++]=0;
        const unsigned period=mode==RAINBOW ? 12 : mode==FADE ? 36 : mode==BLINK ? 76 : 1;
        step=(step+1)%period;
    }

    const uint32_t* samples() const { return pwm; }

private:
    uint32_t scaled(uint32_t value) const { return (value*brightness+50)/100; }
    uint32_t pwm[slots]{};
    volatile uint8_t done=0;
    uint32_t brightness=30;
    uint32_t step=0;
    Rgb_style_t previous=ALLOff;
};
