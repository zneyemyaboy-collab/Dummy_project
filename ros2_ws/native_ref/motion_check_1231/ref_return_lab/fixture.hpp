// CPU-only test doubles for the REF 200 Hz dispatcher and its real feedback parser.
// The runner inserts exact functions from the isolated ARM source into this file.
#include "instances/idle_can_poll.h"
#include "instances/stream_controller.h"
#include "instances/standby_power.h"
#include "instances/return_shadow.hpp"
#include "motion_planner.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <random>
#include <vector>
#define DUMMY_DIRECTED_IDLE_CAN 1
#define DUMMY_STANDBY_POWER 1
#define REF_RETURN_LAB 1
#define ALL 0
#define CHECK(ok) do { if(!(ok)){std::fprintf(stderr,"CHECK line %d: %s\n",__LINE__,#ok);std::exit(11);} }while(false)
using ref_lab::Phase;
using ref_lab::Reason;
using ref_lab::shadow;
using ref_lab::shadowTrace;
using ref_lab::Sample;
using ref_lab::u32;
using ref_lab::ratio;
constexpr u32 pdTRUE=1,portMAX_DELAY=0xffffffff;
constexpr u32 CAN_ID_STD=0,CAN_RTR_DATA=0;
constexpr int CAN1=1,CAN2=2;
static int critical=0;
static u32 clock_us=0;
void taskENTER_CRITICAL(){++critical;CHECK(critical==1);}
void taskEXIT_CRITICAL(){--critical;CHECK(critical==0);}
u32 StreamClockUs(){return clock_us;}
struct ReturnToTest{};
static unsigned pulses=0;
static unsigned faults=0;
u32 ulTaskNotifyTake(u32,u32){
    if(pulses){--pulses;return 1;}
    throw ReturnToTest{};
}
namespace idle_can { Diagnostics diag; }
struct Bus {int Instance=CAN1;};
Bus fake;
struct CAN_context {Bus* handle=&fake; u32 unexpected_errors=0;};
struct CAN_RxHeaderTypeDef {u32 StdId=0,IDE=0,RTR=0,DLC=8;};
using CAN_TxHeaderTypeDef=CAN_RxHeaderTypeDef;
CAN_context context1;
CAN_context* get_can_ctx(Bus* b){return b?&context1:nullptr;}
// Host-only capture of the unmodified actuator serializer. These bytes are never
// handed to a bus. There is deliberately no USB, HAL transmit or enable class.
static struct Captured { u32 count=0, lastId=0; float revolutions=0,motorRps=0; } dataSink;
void CanSendMessage(CAN_context* ctx,uint8_t *data,CAN_TxHeaderTypeDef* h) {
    CHECK(ctx==&context1 && h->DLC==8 && h->IDE==0 && h->RTR==0 && !critical);
    CHECK((h->StdId&127)==7);
    CHECK((h->StdId>>7)>=1 && (h->StdId>>7)<=6);
    dataSink.lastId=h->StdId;
    std::memcpy(&dataSink.revolutions,data,4);
    std::memcpy(&dataSink.motorRps,data+4,4);
    ++dataSink.count;
}

struct Joints {float a[6];};
struct CtrlStepMotor {
    enum State{RUNNING,FINISH,STOP};
    State state=STOP;
    uint8_t reduction=50,nodeID=0;
    bool inverseDirection=false;
    float angleLimitMin=0,angleLimitMax=0,angle=0;
    u32 lastReplyUs=0;
    float temperature=0;
    uint8_t canBuf[8]{};
    CAN_TxHeaderTypeDef txHeader{};
    Bus* hcan=&fake;
    void UpdateAngleCallback(float,bool);
    void SetPositionWithVelocityLimit(float,float);
    void SetAngleWithVelocityLimit(float,float);
};
struct DummyRobot {
    Bus* hcan=&fake;
    enum {DEFAULT_COMMAND_MODE=2,COMMAND_STREAM=5};
    unsigned commandMode=2;
    bool isEnabled=false,isRGBEnabled=false;
    uint8_t jointsStateFlag=0;
    Joints REST_POSE={{0,-75,180,0,0,0}},currentJoints=REST_POSE,targetJoints=REST_POSE,initPose=REST_POSE;
    Joints dynamicJointSpeeds={{.5f,.5f,.5f,1.5f,1.5f,1.5f}};
    StandbyPower standbyPower;
    stream::Controller streamCtrl;
    u32 streamWatchdog=0,streamClamped=0,streamFault=0;
    CtrlStepMotor* motorJ[7]{};
    CtrlStepMotor motors[7]{};
    DummyRobot(){
        for(int j=1;j<=6;j++){
            auto &m=motors[j];
            m.nodeID=j; m.reduction=ratio[j-1]; m.inverseDirection=j==2||j==4||j==5;
            m.angleLimitMin=ref_lab::lower[j-1]; m.angleLimitMax=ref_lab::upper[j-1];
            motorJ[j]=&m;
        }
    }
    void UpdateJointAnglesCallback();
    void UpdateJointPose6D(){}
    void ReturnTick();
    Sample ReturnSample() const;
    void SetEnable(bool);
    void Reboot();
    void Resting();
    void Homing();
    void CalibrateHomeOffset();
    void StreamEnd();
    void SetJointSpeed(float);
    void SetCommandMode(u32);
    bool StreamBegin(uint32_t,float,float);
    size_t StreamState(const uint8_t*,size_t,uint8_t*,size_t);
    size_t StreamExchange(const uint8_t*,size_t,uint8_t*,size_t);
    size_t StandbyCommand(const uint8_t*,size_t,uint8_t*,size_t);
    struct CommandHandler {
        int clears=0;
        void ClearFifo(){++clears;}
        void EmergencyStop();
    } commandHandler;
};
DummyRobot dummy;
static void RejectBenchConflict();
