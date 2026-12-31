// Dedicated S62 hardware only. STM32F103CBT6 + 12MHz HSE. No USB, flash-write, broadcast or motor-board opcodes.
// Uses ST CMSIS device headers and startup from the local Ren Motor-35 project; see build.py.
#include "stm32f103xb.h"
#include "control.hpp"
#include "board_profile.hpp"
using namespace s62;
namespace {
constexpr uint32_t cpu=72000000u;
constexpr uint32_t Enable=1u<<13;
constexpr uint32_t led=1u<<13;
inline void emergency(){
    GPIOB->BRR=Enable;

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
    RCC->APB2ENR=RCC_APB2ENR_AFIOEN|RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_IOPCEN;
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
    RCC->APB2ENR|=RCC_APB2ENR_ADC1EN|RCC_APB2ENR_USART1EN;
    RCC->APB1ENR|=RCC_APB1ENR_CAN1EN|RCC_APB1ENR_TIM3EN;
    // Only CAN remaps. The local transceiver is on PA9/PA10, direction PA8.
    AFIO->MAPR=AFIO_MAPR_SWJ_CFG_JTAGDISABLE|AFIO_MAPR_CAN_REMAP_REMAP2;
    for(unsigned i=0;i<4;i++)pin(GPIOA,i,0);
    pin(GPIOB,0,4);pin(GPIOB,12,4);pin(GPIOB,14,4);pin(GPIOB,15,4);
    pin(GPIOA,8,2);pin(GPIOA,9,11);pin(GPIOA,10,4);
    USART1->BRR=profile::cfg.kind==Type::Step15?625u:1250u; // 115200 / 57600
    USART1->CR1=USART_CR1_UE|USART_CR1_RE|USART_CR1_TE;
}
// No busy waiting on actuator replies. Service RX on each poll of the 8 kHz ADC.
struct Port{
    Packet tx{},rx{};unsigned at=0;bool writing=false,active=false;
    uint32_t start=0,stamp=0;
    void reset(){
        GPIOA->BRR=1u<<8;writing=active=false;at=0;rx.size=0;
        (void)USART1->SR;(void)USART1->DR;
    }
    void launch(const Packet& p){
        if(!p.size)return;
        tx=p;at=rx.size=0;active=writing=true;start=stamp=DWT->CYCCNT;
        GPIOA->BSRR=1u<<8;wait_cycles(216);
    }
    void poll(Controller& c,uint32_t tick){
        if(!c.power()){if(active)reset();return;}
        const uint32_t sr=USART1->SR;
        const uint32_t now=DWT->CYCCNT;
        if(writing){
            if(sr&USART_SR_RXNE)(void)USART1->DR; // TTL self echo
            if((sr&USART_SR_TXE)&&at<tx.size){USART1->DR=tx.bytes[at++];return;}
            if(at==tx.size&&(sr&USART_SR_TC)){
                (void)USART1->DR;GPIOA->BRR=1u<<8;writing=false;stamp=now;
            }
            return;
        }
        if(!active){if(sr&USART_SR_RXNE)(void)USART1->DR;return;}
        if(now-start>cpu/42){reset();c.trip(Fault::Sensor);return;}
        if(sr&(USART_SR_FE|USART_SR_NE|USART_SR_ORE|USART_SR_PE)){
            (void)USART1->DR;reset();c.trip(Fault::Sensor);return;
        }
        if(sr&USART_SR_RXNE){
            auto b=uint8_t(USART1->DR);stamp=now;
            if(rx.size>=sizeof(rx.bytes)){reset();c.trip(Fault::Sensor);return;}
            rx.bytes[rx.size++]=b;
            bool B=profile::cfg.kind==Type::Step15;
            unsigned expected=B?(rx.size<3?0:(rx.bytes[2]==0x40?9:rx.bytes[2]==0x31?10:5)):
                (rx.size<7?0:unsigned(u16(rx.bytes+5))+7u);
            if(expected&&rx.size>=expected){
                bool accepted=c.receive(tick,rx);
                active=!accepted&&c.power();rx.size=0;
            }
        }
        if(rx.size&&now-stamp>cpu/330){reset();c.trip(Fault::Sensor);}
    }
};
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
    clock_start();can_start();analog_start();
    Controller c(profile::cfg,profile::drive,uint16_t(DWT->CYCCNT^*(volatile uint32_t*)0x1ffff7e8u));
    Port port;port.reset();
    uint32_t ticks=0,prior=DWT->CYCCNT;bool half=true;
    unsigned live=0,phase=0;Sample shot;
    while(1){
        port.poll(c,ticks);
        if(!c.power())GPIOB->BRR=Enable;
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
        Input in=readADC(ring+(half?0:32),profile::cfg);half=!half;
        uint32_t g=GPIOB->IDR;
        in.b=g&1u;in.pg=g&(1u<<12);in.fl=!(g&(1u<<14));in.permit=g&(1u<<15);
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
        if(profile::drive&&c.power()){
            GPIOB->BSRR=Enable;
            if(!port.active)port.launch(c.transmit(ticks));
        }else{GPIOB->BRR=Enable;if(port.active)port.reset();}
        if(++phase==20){phase=0;shot=c.report(ticks);}
        if(live&&ticks>=20&&phase<4&&in.bus)send(shot.part(phase));
        if(live)--live;
        if(c.error()!=Fault::None?(ticks%200<100):(ticks%1000<70))GPIOC->BRR=led;else GPIOC->BSRR=led;
        IWDG->KR=0xaaaa;
    }
}
