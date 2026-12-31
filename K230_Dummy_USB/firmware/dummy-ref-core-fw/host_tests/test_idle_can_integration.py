"""Compile the actual idle TX, RX, USB refresh, scheduler and state packer against fake HAL.
No ST-Link, USB or serial access. Run with Python and a host C++17 compiler.
"""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def function(path, signature):
    text = (ROOT / path).read_text(encoding="utf-8")
    start = text.index(signature)
    end = text.index("\n}", start)
    return text[start:end+2]


HARNESS = r"""
#define DUMMY_DIRECTED_IDLE_CAN 1
#include <cstdint>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <limits>
#include "instances/idle_can_poll.h"
#include "instances/stream_controller.h"

namespace idle_can { Diagnostics diag; }
constexpr int CAN1=1,CAN2=2,CAN_ID_STD=0,CAN_RTR_DATA=0,osOK=0,HAL_OK=0;
constexpr int sem_can1_tx=1;
struct Bus {int Instance;};
struct CAN_context { Bus *handle; unsigned unexpected_errors=0; };
Bus hcan1{CAN1};
CAN_context can1Ctx{&hcan1};
struct CAN_TxHeaderTypeDef { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; };
using CAN_RxHeaderTypeDef=CAN_TxHeaderTypeDef;
bool available=true, txFails=false;
int submits=0;
int osSemaphoreAcquire(int sem,int timeout) {
    assert(sem==1 && timeout==0);
    if(!available) return 1;
    available=false;
    return osOK;
}
void osSemaphoreRelease(int sem) { assert(!available && sem==1); available=true; }
CAN_TxHeaderTypeDef sent;
int HAL_CAN_AddTxMessage(Bus* bus,CAN_TxHeaderTypeDef* h,uint8_t* b,uint32_t* slot) {
    assert(bus==&hcan1 && !available && h->IDE==0 && h->RTR==0 && h->DLC==8);
    assert((h->StdId&127)==0x23 && (h->StdId>>7)>=1 && (h->StdId>>7)<=6);
    for (int i=0;i<8;++i)assert(b[i]==0);
    *slot=1; sent=*h; ++submits;
    return txFails ? 1 : HAL_OK;
}
uint32_t nowUs=0;
uint32_t StreamClockUs(){return nowUs;}
CAN_context* get_can_ctx(Bus*) {return &can1Ctx;}
int legacy=0;
void CanSendMessage(CAN_context*,uint8_t*,CAN_TxHeaderTypeDef* h){
    ++legacy; assert((h->StdId&127)==0x23);
}
struct CtrlStepMotor {
    enum {FINISH,RUNNING};
    int nodeID=0, state=0;
    Bus* hcan=&hcan1;
    uint8_t canBuf[8]{};
    CAN_TxHeaderTypeDef txHeader{};
    uint32_t lastReplyUs=0, temperature=0;
    float angle=0, reduction=50;
    bool inverseDirection=false;
    void UpdateAngle();
    void UpdateAngleCallback(float,bool);
};
void taskENTER_CRITICAL(){}
void taskEXIT_CRITICAL(){}
struct DummyRobot {
    CtrlStepMotor* motorJ[7]{};
    bool isEnabled=false;
    uint8_t jointsStateFlag=0;
    stream::Controller streamCtrl;
    struct {float a[6]{};} currentJoints,targetJoints;
    enum {COMMAND_TARGET_POINT_SEQUENTIAL,COMMAND_TARGET_POINT_INTERRUPTABLE,
          COMMAND_CONTINUES_TRAJECTORY,COMMAND_MOTOR_TUNING,COMMAND_STREAM};
    int commandMode=COMMAND_STREAM, motion=0,fk=0;
    struct {void Tick(int){assert(false);}} tuningHelper;
    void UpdateJointAnglesCallback(){for(int i=1;i<7;i++)currentJoints.a[i-1]=motorJ[i]->angle;}
    void MoveJoints(decltype(targetJoints)){assert(false);}
    void StreamTick(){++motion;}
    bool IsEnabled(){return isEnabled;}
    void UpdateJointPose6D(){++fk;}
    size_t StreamState(const uint8_t*,size_t,uint8_t*,size_t);
} dummy;
using TickType_t=uint32_t;
constexpr int pdTRUE=1;
constexpr TickType_t portMAX_DELAY=~0u;
constexpr TickType_t pdMS_TO_TICKS(unsigned n){return n;}
int events=0;
struct Done{};
uint32_t ulTaskNotifyTake(int,TickType_t timeout){
    if(!available)osSemaphoreRelease(1);
    ++events;
    // Two idle periods then enable between the third real tick and its timeout.
    if(events==8)dummy.isEnabled=true;
    if(events==10)throw Done{};
    bool real=events==1 || events==4 || events==7 || events==9;
    assert(timeout==(real?portMAX_DELAY:2));
    nowUs+=real?1000:2000;
    return real;
}
"""
TESTS = r"""
static unsigned age(){
    uint8_t data[30]{};
    assert(dummy.StreamState(nullptr,0,data,30)==30);
    return data[26];
}
int main(){
    CtrlStepMotor motors[7]{};
    for(int i=0;i<7;++i){ motors[i].nodeID=i; dummy.motorJ[i]=motors+i; }
    assert(age()==255);
    assert(!TrySendIdleAngle(0) && !TrySendIdleAngle(7) && !TrySendIdleAngle(255));
    txFails=true;
    assert(!TrySendIdleAngle(1) && available && can1Ctx.unexpected_errors==1);
    txFails=false;
    assert(TrySendIdleAngle(1) && !available);
    assert(!TrySendIdleAngle(2) && !available);
    osSemaphoreRelease(1);
    int before=submits;
    try {ThreadControlLoopFixUpdate(nullptr);} catch(const Done&){}
    assert(submits-before==7 && dummy.motion==1 && dummy.fk==4);
    assert(!idle_can::diag.periodic);
    motors[0].UpdateAngle(); assert(legacy==1);
    idle_can::diag.periodic=true;
    motors[0].UpdateAngle(); assert(legacy==1 && idle_can::diag.mergedRefreshes==1);
    motors[3].UpdateAngle(); assert(legacy==2);
    dummy.isEnabled=false;
    assert(age()==255); // requests do not fabricate feedback
    uint8_t data[8]{};
    float pos=.25f;
    std::memcpy(data,&pos,4);
    data[4]=1;
    for(unsigned i=1;i<=6;i++){
        assert(TrySendIdleAngle(i));
        assert(sent.StdId==i*128+35);
        osSemaphoreRelease(1);
        nowUs+=1500;
        OnCanMessage(&can1Ctx,&sent,data);
        assert(idle_can::diag.axis[i-1].replies==1);
        assert(i==6?age()==7:age()==255);
    }
    nowUs+=20000;
    assert(age()==27);
    const uint32_t last=motors[6].lastReplyUs;
    auto malformed=sent;
    for (unsigned id : {0u,7u,8u,15u}) {
        malformed.StdId=(id<<7)|0x23;
        OnCanMessage(&can1Ctx,&malformed,data);
        malformed.StdId=(id<<7)|0x25;
        OnCanMessage(&can1Ctx,&malformed,data);
    }
    malformed=sent;malformed.DLC=4;OnCanMessage(&can1Ctx,&malformed,data);
    malformed=sent;malformed.RTR=2;OnCanMessage(&can1Ctx,&malformed,data);
    malformed=sent;malformed.IDE=4;OnCanMessage(&can1Ctx,&malformed,data);
    pos=std::numeric_limits<float>::quiet_NaN();
    std::memcpy(data,&pos,4);
    OnCanMessage(&can1Ctx,&sent,data);
    assert(idle_can::diag.invalidRx==12 && motors[6].lastReplyUs==last && age()==27);
    nowUs+=400000; assert(age()==255);
    puts("PASS real control loop, CAN TX/RX, USB refresh, timeout and age serialization");
}
"""


def test_integrated():
    source = HARNESS + "\n#include <initializer_list>\n"
    for file, start in [
        ("Bsp/communication/interface_can.cpp", "bool TrySendIdleAngle("),
        ("Robot/actuators/ctrl_step/ctrl_step.cpp","void CtrlStepMotor::UpdateAngle()"),
        ("Robot/actuators/ctrl_step/ctrl_step.cpp","void CtrlStepMotor::UpdateAngleCallback("),
        ("UserApp/protocols/can_protocol.cpp","void OnCanMessage("),
        ("Robot/instances/dummy_robot.cpp","size_t DummyRobot::StreamState("),
        ("UserApp/main.cpp","void ThreadControlLoopFixUpdate("),
    ]:
        source += function(file, start) + "\n"
    with tempfile.TemporaryDirectory() as d:
        cpp=Path(d)/"integration.cpp"
        cpp.write_text(source + TESTS, encoding="utf-8")
        exe=Path(d)/"integration.exe"
        subprocess.run([os.getenv("HOST_CXX","g++"), "-std=c++17", "-O2", "-static",
                        "-I",str(ROOT/"Robot"),str(cpp),str(ROOT/"Robot/instances/stream_controller.cpp"),
                        "-o",str(exe)], check=True)
        subprocess.run([str(exe)], check=True, timeout=15)


if __name__=="__main__":
    test_integrated()
