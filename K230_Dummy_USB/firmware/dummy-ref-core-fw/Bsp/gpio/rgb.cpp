#include "rgb.hpp"
#ifdef DUMMY_RGB_RING
#include <tim.h>

bool RGB::Run(Rgb_style_t mode) {
    render(mode);
    done = 0;
    if (HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_4, pwm, slots) != HAL_OK)
        return false;
    const uint32_t start = HAL_GetTick();
    while (!done) {
        if (HAL_GetTick() - start >= 5) {
            HAL_TIM_PWM_Stop_DMA(&htim2, TIM_CHANNEL_4);
            return false;
        }
    }
    return true;
}
#else

RGB::RGB(uint8_t m) {
    //init here
}

void RGB::Run(RGB::Rgb_style_t mode) {
    switch (mode) {
        case RAINBOW: {
            RainBow();
            break;
        }
        case FADE:{
            Fade();
            break;
        }
        case BLINK:{
            Blink();
            break;
        }
        case ALLRed:{
            PureColor(ALLRed);
            break;
        }
        case ALLGreen:{
            PureColor(ALLGreen);
            break;
        }
        case ALLBlue:{
            PureColor(ALLBlue);
            break;
        }
        default:
            break;
    }
}

void RGB::Interrupt(uint8_t flag) {
    data_sentflag = flag;
}
#endif


