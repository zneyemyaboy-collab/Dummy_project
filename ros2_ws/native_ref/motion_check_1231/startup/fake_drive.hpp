// PC-only test double. The extracted firmware functions are appended in test_candidate.py.
// Nothing is linked to a USB or motion transport.
#include "instances/idle_can_poll.h"
#include "instances/stream_controller.h"
#include "instances/standby_power.h"
#include "instances/rest_start.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <algorithm>
#define DUMMY_STANDBY_POWER 1

static bool critical=false;
static uint32_t clock_us=4000;
void taskENTER_CRITICAL(){ assert(!critical); critical=true; }
void taskEXIT_CRITICAL(){ assert(critical); critical=false; }
uint32_t StreamClockUs(){ assert(critical); return clock_us; }
namespace idle_can { Diagnostics diag; }
struct Joints { float a[6]; };
namespace DOF6Kinematic { using Joint6D_t=Joints; }
struct MockDrive {
    int reduction=50;
    uint32_t lastReplyUs=clock_us-9600u;
    int enables=0, disables=0, targets=0;
    float position=0,limit=0;
    void SetEnable(bool on) {assert(!critical); on?++enables:++disables;}
    void SetAngleWithVelocityLimit(float q,float v){
        assert(!critical); ++targets; position=q; limit=v;
    }
};
struct DummyRobot {
    enum{ ALL=0, DEFAULT_COMMAND_MODE=2, COMMAND_STREAM=5};
    int commandMode=DEFAULT_COMMAND_MODE;
    bool isEnabled=false;
    Joints REST_POSE={{0,-75,180,0,0,0}};
    Joints targetJoints=REST_POSE,initPose=REST_POSE,currentJoints=REST_POSE;
    Joints dynamicJointSpeeds={{.5f,.5f,.5f,1.5f,1.5f,1.5f}};
    StandbyPower standbyPower;
    stream::Controller streamCtrl;
    uint32_t streamWatchdog=0,streamClamped=0;
    MockDrive motors[7]; MockDrive *motorJ[7]{};
    DummyRobot(){
        for(unsigned i=0;i<7;++i)motorJ[i]=&motors[i];
        motors[6].reduction=1;
        for(auto &a:idle_can::diag.axis){a.seen=true;a.stale=false;}
    }
    void SetCommandMode(uint32_t mode){commandMode=mode;}
    void MoveJoints(Joints _joints);
    void SetEnable(bool on);
};
