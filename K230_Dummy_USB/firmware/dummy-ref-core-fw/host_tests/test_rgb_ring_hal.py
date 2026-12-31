"""Test the firmware's LED endpoint, main loop and PWM implementation with a fake timer."""
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[1]


def extract(path,signature):
    text=(ROOT/path).read_text(encoding="utf-8")
    start=text.index(signature)
    return text[start:text.index("\n}",start)+2]


HEAD=r"""
#include "rgb_ring.hpp"
#include "standby_power.h"
#include <cassert>
#include <cstdio>
#include <cstddef>
#define DUMMY_STANDBY_POWER 1
#define DUMMY_RGB_RING 1
int htim2;
constexpr int TIM_CHANNEL_4=4, HAL_OK=0;
RGB rgb;
uint32_t tick=UINT32_MAX-2;
int transmissions=0,stops=0;
bool timeout=false,failed=false;
int HAL_TIM_PWM_Start_DMA(int* timer,int ch,uint32_t* p,unsigned n) {
    assert(timer==&htim2 && ch==4 && n==RGB::slots && p==rgb.samples());
    ++transmissions;
    if(failed)return -1;
    if(!timeout)rgb.Interrupt(1);
    return HAL_OK;
}
void HAL_TIM_PWM_Stop_DMA(int*,int){++stops;}
uint32_t HAL_GetTick(){return tick++;}
void taskENTER_CRITICAL(){}
void taskEXIT_CRITICAL(){}
struct OneFrame{};
void osDelay(int) {throw OneFrame{};}
struct DummyRobot {
    bool isRGBEnabled=true;
    uint32_t rgbMode=0,rgbBrightness=30;
    StandbyPower standbyPower;
    void SetRGBMode(uint32_t);
    void SetRGBEnable(bool);
    bool GetRGBEnabled();
    uint32_t GetRGBMode();
    uint32_t GetRGBBrightness() const {return rgbBrightness;}
    size_t RGBBrightness(const uint8_t*,size_t,uint8_t*,size_t);
} dummy;
"""

TAIL=r"""
static void frame(){
    const int old=transmissions;
    try{ThreadRGBUpdate(nullptr);}catch(const OneFrame&){}
    assert(transmissions==old+1);
    for(unsigned n=24*RGB::count;n<RGB::slots;n++)assert(rgb.samples()[n]==0);
}
static void check(uint32_t grb){
    for(unsigned i=0;i<RGB::count;i++){
        uint32_t decoded=0;
        for(unsigned k=0;k<24;++k){
            uint32_t value=rgb.samples()[24*i+k];
            assert(value==30||value==70);
            decoded=(decoded<<1)|(value==70);
        }
        assert(decoded==grb);
    }
}
int main(){
    uint8_t data[4]{};
    assert(dummy.RGBBrightness(nullptr,0,data,4)==4 && data[0]==30 && data[2]==1);
    dummy.SetRGBMode(7);
    frame();check(0x4d4d4d);
    for(int i=0;i<=100;++i){
        uint8_t b=i;
        assert(dummy.RGBBrightness(&b,1,data,4)==4);
        assert(data[0]==i && data[1]==7 && data[2] && data[3]==0);
        frame();check(((i*255u+50u)/100u)*0x010101u);
        frame();check(((i*255u+50u)/100u)*0x010101u);
    }
    uint8_t invalid=101;
    assert(dummy.RGBBrightness(&invalid,1,data,4)==4 && data[3]==255 && data[0]==100);
    assert(dummy.RGBBrightness(nullptr,1,data,4)==4 && data[3]==255);
    assert(dummy.RGBBrightness(&invalid,2,data,4)==4 && data[3]==255);
    assert(dummy.RGBBrightness(&invalid,1,data,3)==0);
    dummy.SetRGBMode(123);
    frame();check(0xffffff);
    dummy.SetRGBMode(6);
    frame();check(0);
    assert(!dummy.isRGBEnabled);
    uint8_t b=50;
    dummy.RGBBrightness(&b,1,data,4);
    frame();check(0);
    dummy.SetRGBEnable(true);
    frame();check(0x808080);
    dummy.SetRGBMode(3);frame();check(0x003200);
    dummy.SetRGBMode(4);frame();check(0x320000);
    dummy.SetRGBMode(5);frame();check(0x000032);
    for(unsigned mode=0;mode<6;++mode){
        dummy.SetRGBMode(mode);
        b=0;
        dummy.RGBBrightness(&b,1,data,4);
        for(int k=0;k<80;k++){frame();check(0);}
    }
    b=40;
    dummy.RGBBrightness(&b,1,data,4);
    dummy.SetRGBEnable(false);
    dummy.standbyPower.requested=true;
    dummy.SetRGBEnable(true);
    dummy.SetRGBMode(7);
    b=80;
    dummy.RGBBrightness(&b,1,data,4);
    assert(!dummy.isRGBEnabled && data[0]==40 && data[3]!=0);
    failed=true;frame();assert(!dummy.standbyPower.rgbOff);
    failed=false;timeout=true;frame();assert(!dummy.standbyPower.rgbOff && stops==1);
    timeout=false;frame();check(0);assert(dummy.standbyPower.rgbOff);
    dummy.standbyPower.requested=false;
    frame();check(0);
    assert(!dummy.standbyPower.rgbOff && !dummy.isRGBEnabled);
    puts("PASS RGB: 12 pixels, 101 brightness values, GRB, black, sleep, DMA error/timeout");
}
"""


def test_ring():
    code=HEAD
    for sig in ("void DummyRobot::SetRGBEnable(", "bool DummyRobot::GetRGBEnabled(",
                "void DummyRobot::SetRGBMode(", "uint32_t DummyRobot::GetRGBMode(",
                "size_t DummyRobot::RGBBrightness("):
        code+="\n"+extract("Robot/instances/dummy_robot.cpp",sig)
    code+="\n"+extract("Bsp/gpio/rgb.cpp","bool RGB::Run(")
    code+="\n"+extract("UserApp/main.cpp","void ThreadRGBUpdate(")
    with tempfile.TemporaryDirectory() as d:
        f=Path(d)/"ring.cpp"
        f.write_text(code+TAIL,encoding="utf8")
        exe=f.with_suffix(".exe")
        subprocess.run(["g++","-std=c++17","-O2","-static","-I",str(ROOT/"Bsp/gpio"),
                        "-I",str(ROOT/"Robot/instances"),str(f),"-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True,timeout=10)


if __name__=="__main__":
    test_ring()
