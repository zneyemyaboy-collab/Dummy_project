// Dedicated GV5 hardware only. STM32F103CBT6 + 12MHz HSE. No USB, flash-write, broadcast or motor-board opcodes.
// Uses ST CMSIS device headers and startup from the local Ren Motor-35 project; see build.py.
#include "stm32f103xb.h"
#include "gv5_control.hpp"
#include "board_profile.hpp"
using namespace gv5;
namespace {
constexpr uint32_t cpu=72000000u;
constexpr uint32_t Enable=1u<<13;
constexpr uint32_t led=1u<<13;
inline void emergency(){
    GPIOB->BRR=Enable;
    TIM1->BDTR=0;
    GPIOA->BRR=1u<<8;
    GPIOA->CRH=(GPIOA->CRH&~15u)|2u;
}
[[noreturn]] void halt(){
    emergency(); // external 10k pull-down also holds SHDN low while booting
    for(;;)__NOP(); // watchdog timeout
}
void wait_cycles(uint32_t n){uint32_t t=DWT->CYCCNT;while(DWT->CYCCNT-t<n)__NOP();}
void pin(GPIO_TypeDef *port,unsigned n,uint32_t val){
    auto& reg=n<8?port->CRL:port->CRH;
    unsigned shift=4*(n&7);reg=(reg&~(15u<<shift))|(val<<shift);
}
void clock_start(){
    RCC->APB2ENR=RCC_APB2ENR_AFIOEN|RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_IOPCEN|RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    GPIOB->BRR=Enable;pin(GPIOB,13,2);
    emergency();
    GPIOC->BSRR=led;pin(GPIOC,13,2);
    // Independent watchdog. A failed clock startup always goes back to reset with power off.
    IWDG->KR=0xcccc;IWDG->KR=0x5555;IWDG->PR=3;IWDG->RLR=160;
    while(IWDG->SR!=0){} IWDG->KR=0xaaaa;
    FLASH->ACR=FLASH_ACR_PRFTBE|FLASH_ACR_LATENCY_2;
    RCC->CR|=RCC_CR_HSEON;
    while(!(RCC->CR&RCC_CR_HSERDY)){}
    RCC->CFGR=RCC_CFGR_HPRE_DIV1|RCC_CFGR_PPRE1_DIV2|RCC_CFGR_PPRE2_DIV1|
        RCC_CFGR_ADCPRE_DIV6|RCC_CFGR_PLLSRC|RCC_CFGR_PLLMULL6;
    RCC->CR|=RCC_CR_PLLON;
    while(!(RCC->CR&RCC_CR_PLLRDY)){}
    RCC->CFGR|=RCC_CFGR_SW_PLL;
    while((RCC->CFGR&RCC_CFGR_SWS)!=RCC_CFGR_SWS_PLL){}
    RCC->CR|=RCC_CR_CSSON;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    RCC->AHBENR|=RCC_AHBENR_DMA1EN;
    RCC->APB2ENR|=RCC_APB2ENR_ADC1EN|RCC_APB2ENR_SPI1EN;
    RCC->APB1ENR|=RCC_APB1ENR_CAN1EN|RCC_APB1ENR_TIM3EN;
    // PA15,PB3/4/5 SPI1. PB8/9 bxCAN. PA13/14 remain on SWD. UART pins are not required.
    AFIO->MAPR=AFIO_MAPR_SWJ_CFG_JTAGDISABLE|AFIO_MAPR_CAN_REMAP_REMAP2|
               AFIO_MAPR_SPI1_REMAP|AFIO_MAPR_USART1_REMAP;
    GPIOA->BSRR=(1u<<15);pin(GPIOA,15,2);
    for(int i=0;i<4;++i)pin(GPIOA,i,0);
    pin(GPIOB,12,4);pin(GPIOB,14,4);pin(GPIOB,15,4);
}
void pwm_start(){
    TIM1->PSC=71;TIM1->ARR=19999;TIM1->CCR1=0;
    TIM1->CCMR1=TIM_CCMR1_OC1M_2|TIM_CCMR1_OC1M_1|TIM_CCMR1_OC1PE;
    TIM1->CCER=TIM_CCER_CC1E;TIM1->BDTR=0;
    TIM1->EGR=TIM_EGR_UG;TIM1->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;
}
void apply(const Controller& c){
    if((!gv5profile::drive&&!gv5profile::load_only)||!c.power()){emergency();return;}
    GPIOB->BSRR=Enable;
    if(gv5profile::load_only||!c.pwm()){TIM1->BDTR=0;return;}
    if(c.pwm()<500||c.pwm()>2500)halt();
    TIM1->CCR1=c.pwm();
    if(!(TIM1->BDTR&TIM_BDTR_MOE)){
        // A fresh, complete first pulse. Start in low interval, latch at rollover.
        TIM1->CR1=TIM_CR1_ARPE;TIM1->EGR=TIM_EGR_UG;TIM1->CNT=19000;
        pin(GPIOA,8,10);
        TIM1->BDTR=TIM_BDTR_MOE;TIM1->CR1|=TIM_CR1_CEN;
    }
}
void spi_start(){
    pin(GPIOB,3,11);pin(GPIOB,4,8);GPIOB->BSRR=1u<<4;pin(GPIOB,5,11);
    SPI1->CR1=SPI_CR1_CPHA|SPI_CR1_CPOL|SPI_CR1_MSTR|SPI_CR1_BR_2|SPI_CR1_SSI|SPI_CR1_SSM|SPI_CR1_DFF;
    SPI1->CR1|=SPI_CR1_SPE;
}
bool spi(uint16_t reg,uint16_t& rx){
    uint32_t t=DWT->CYCCNT;
    GPIOA->BRR=1u<<15;wait_cycles(34);
    SPI1->DR=reg;
    while(!(SPI1->SR&SPI_SR_RXNE)){
        if(DWT->CYCCNT-t>cpu/40000){GPIOA->BSRR=1u<<15;return false;}
    }
    rx=uint16_t(SPI1->DR);
    while(SPI1->SR&SPI_SR_BSY){
        if(DWT->CYCCNT-t>cpu/40000){GPIOA->BSRR=1u<<15;return false;}
    }
    wait_cycles(40);GPIOA->BSRR=1u<<15;wait_cycles(80);
    return (SPI1->SR&(SPI_SR_OVR|SPI_SR_MODF))==0;
}
bool encoder(uint16_t& angle){
    for(int attempt=0;attempt<3;attempt++){
        uint16_t a,b;
        if(!spi(0x8300,a)||!spi(0x8400,b))return false;
        if(mt6816(uint16_t((a<<8)|(b&255)),angle))return true;
    }
    return false;
}
alignas(4) volatile uint16_t ring[64];
void analog_start(){
    ADC1->CR1=ADC_CR1_SCAN;
    // ADC clock 12 MHz, 71.5+12.5 cycles/channel. 28 us per scan, one scan per 125 us.
    ADC1->SMPR2=(6u<<0)|(6u<<3)|(6u<<6)|(6u<<9);
    ADC1->SQR1=3u<<20;ADC1->SQR2=0;ADC1->SQR3=(1u<<5)|(2u<<10)|(3u<<15);
    TIM3->PSC=0;TIM3->ARR=8999;TIM3->EGR=TIM_EGR_UG;TIM3->CR2=TIM_CR2_MMS_1;
    ADC1->CR2=ADC_CR2_ADON;wait_cycles(7200);
    ADC1->CR2|=ADC_CR2_RSTCAL;while(ADC1->CR2&ADC_CR2_RSTCAL){}
    ADC1->CR2|=ADC_CR2_CAL;while(ADC1->CR2&ADC_CR2_CAL){}
    DMA1_Channel1->CCR=0;DMA1_Channel1->CNDTR=64;
    DMA1_Channel1->CPAR=reinterpret_cast<uint32_t>(&ADC1->DR);
    DMA1_Channel1->CMAR=reinterpret_cast<uint32_t>(&ring[0]);
    DMA1->IFCR=DMA_IFCR_CGIF1;
    DMA1_Channel1->CCR=DMA_CCR_PL_1|DMA_CCR_MSIZE_0|DMA_CCR_PSIZE_0|DMA_CCR_MINC|DMA_CCR_CIRC|DMA_CCR_EN;
    ADC1->CR2=ADC_CR2_ADON|ADC_CR2_EXTTRIG|ADC_CR2_EXTSEL_2|ADC_CR2_DMA;
    TIM3->CR1=TIM_CR1_CEN;
}
void can_start(){
    pin(GPIOB,8,8);GPIOB->BSRR=1u<<8;
    GPIOB->BSRR=1u<<9;pin(GPIOB,9,2);
    CAN1->MCR=CAN_MCR_INRQ|CAN_MCR_NART|CAN_MCR_TXFP;
    while(!(CAN1->MSR&CAN_MSR_INAK)){}
    // 36MHz / 3 / (1+8+3) = 1Mbps. Receive only the new node 7 ID, STD DATA, 8 bytes.
    CAN1->BTR=(2u<<20)|(7u<<16)|2u;
    CAN1->FMR|=CAN_FMR_FINIT;CAN1->FA1R=0;
    CAN1->FS1R=1;CAN1->FM1R=0;CAN1->FFA1R=0;
    CAN1->sFilterRegister[0].FR1=uint32_t(RX)<<21;
    CAN1->sFilterRegister[0].FR2=(0x7ffu<<21)|CAN_RI0R_IDE|CAN_RI0R_RTR;
    CAN1->FA1R=1;CAN1->FMR&=~CAN_FMR_FINIT;
    pin(GPIOB,9,11);CAN1->MCR&=~CAN_MCR_INRQ;
    while(CAN1->MSR&CAN_MSR_INAK){}
}
bool read_cmd(Cmd& c){
    auto& r=CAN1->sFIFOMailBox[0];
    uint32_t id=r.RIR,l=r.RDTR&15u,a=r.RDLR,b=r.RDHR;
    CAN1->RF0R=CAN_RF0R_RFOM0;
    uint8_t d[8];for(int i=0;i<4;++i){d[i]=uint8_t(a>>(8*i));d[4+i]=uint8_t(b>>(8*i));}
    return Cmd::parse(id>>21,id&4u,id&2u,l,d,c);
}
void send(const Frame& f){
    // Only one outstanding status frame; never spin or replay after a bus failure.
    if(!(CAN1->TSR&CAN_TSR_TME0)){CAN1->TSR=CAN_TSR_ABRQ0;return;}
    auto& m=CAN1->sTxMailBox[0];const auto d=f.data;
    m.TDTR=8;m.TDLR=u16(d)|(uint32_t(u16(d+2))<<16);m.TDHR=u16(d+4)|(uint32_t(u16(d+6))<<16);
    m.TIR=(uint32_t(f.id)<<21)|CAN_TI0R_TXRQ;
}
}
extern "C" void _init(){} // no newlib crt0; ST startup owns reset
extern "C" void SystemInit(){SCB->VTOR=FLASH_BASE;}
extern "C" void HardFault_Handler(){halt();}
extern "C" void NMI_Handler(){RCC->CIR=RCC_CIR_CSSC;halt();}
int main(){
    clock_start();pwm_start();spi_start();can_start();analog_start();
    Controller c(gv5profile::cfg,gv5profile::drive,uint16_t(DWT->CYCCNT^*(volatile uint32_t*)0x1ffff7e8u),gv5profile::load_only);
    uint32_t ticks=0,prior=DWT->CYCCNT;bool half=true;
    unsigned live=0,phase=0;Sample shot;
    while(1){
        uint32_t f=DMA1->ISR;
        if(f&DMA_ISR_TEIF1)halt();
        if(!(f&(DMA_ISR_HTIF1|DMA_ISR_TCIF1))){
            if(DWT->CYCCNT-prior>cpu/500)halt();
            continue;
        }
        uint32_t now=DWT->CYCCNT;
        if((f&(DMA_ISR_HTIF1|DMA_ISR_TCIF1))!=(half?DMA_ISR_HTIF1:DMA_ISR_TCIF1)||now-prior>cpu/600)halt();
        prior=now;++ticks;
        DMA1->IFCR=half?DMA_IFCR_CHTIF1:DMA_IFCR_CTCIF1;
        ADCBlock data;const int offset=half?0:32;
        for(int i=0;i<8;++i)for(int j=0;j<4;++j)data.values[i][j]=ring[offset+i*4+j];
        half=!half;
        Inputs in;data.read(in,gv5profile::cfg);
        in.enc=encoder(in.angle);
        uint32_t g=GPIOB->IDR;in.pg=g&(1u<<12);in.flt=!(g&(1u<<14));in.permit=g&(1u<<15);
        in.bus=!(CAN1->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF))&&!(CAN1->RF0R&CAN_RF0R_FOVR0);
        if(!in.bus){CAN1->RF0R=CAN_RF0R_FOVR0;c.trip(Fault::Bus);}
        c.tick(ticks,in);
        for(int j=0;j<3&&(CAN1->RF0R&CAN_RF0R_FMP0);++j){
            Cmd msg;
            if(read_cmd(msg)){
                if(msg.op==Op::Query)live=1000;
                else if(c.command(ticks,msg))live=1000;
            }
        }
        apply(c);
        if(++phase==20){phase=0;shot=c.report(ticks);}
        if(live&&ticks>=20&&phase<4&&in.bus)send(shot.part(phase));
        if(live)--live;
        if(c.error()!=Fault::None?(ticks%200<100):(ticks%1000<70))GPIOC->BRR=led;else GPIOC->BSRR=led;
        IWDG->KR=0xaaaa;
    }
}
