/* Compile-time compatibility probe only. Static metadata, no MCU register access. */
#include "n32l40x.h"
#include "sample28.h"
_Static_assert(__CORTEX_M==4 && __FPU_PRESENT==1,"Wrong MCU architecture");
_Static_assert(ADC_CH_2_PA1==2 && ADC_CH_3_PA2==3 && ADC_CH_4_PA3==4,"ADC pin names changed");
_Static_assert(GPIO_AF1_CAN==1 && GPIO_AF2_TIM3==2,"Check CAN/TIM3 functions");
_Static_assert(GPIO_AF1_SPI1==1 && GPIO_AF0_SPI1==0,"Check SPI1 multiplexing");
_Static_assert(sizeof(Reading28)<=32,"Observation structure budget");
_Static_assert(TIM3_BASE!=SPI1_BASE && CAN_BASE!=ADC_BASE,"Expected peripherals");
typedef struct {uint16_t mask;char port;uint8_t function;} Pin;
enum { GENERAL_IO=254, UNKNOWN_AF=255 };
const Pin pinmux_review_only[]={
 {GPIO_PIN_11|GPIO_PIN_12,'A',GPIO_AF1_CAN},    /* RX / TX */
 {GPIO_PIN_6|GPIO_PIN_7,'A',GPIO_AF2_TIM3},    /* CH1 / CH2 */
 {GPIO_PIN_0|GPIO_PIN_1,'B',GPIO_AF2_TIM3},    /* CH3 / CH4 */
 {GPIO_PIN_3|GPIO_PIN_4,'B',GPIO_AF1_SPI1},    /* SCK / MISO */
 {GPIO_PIN_5,'B',GPIO_AF0_SPI1},                /* MOSI */
 {GPIO_PIN_6,'B',GENERAL_IO},                   /* manual encoder chip-select */
 {GPIO_PIN_13|GPIO_PIN_14,'A',UNKNOWN_AF}      /* reserved for SWD; no changes */
};
const uint8_t sense_channels[]={ADC_CH_3_PA2, ADC_CH_2_PA1, ADC_CH_4_PA3};
