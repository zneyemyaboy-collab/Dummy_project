"""Exercise the actual firmware stream-to-hold transition with isolated fake motors."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'Robot/instances/dummy_robot.cpp'

HARNESS = r"""
#include "instances/stream_controller.h"
#include "instances/rest_hold.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <cstdint>

static bool critical=false;
static uint32_t now=10000;
void taskENTER_CRITICAL() { assert(!critical); critical=true; }
void taskEXIT_CRITICAL() { assert(critical); critical=false; }
uint32_t StreamClockUs() { return now; }

struct Joints { float a[6]; };
struct Motor {
    int reduction=50;
    uint32_t lastReplyUs=now;
    unsigned writes=0;
    float q=0, cap=0;
    void SetAngleWithVelocityLimit(float goal, float speed) {
        assert(!critical);
        ++writes; q=goal; cap=speed;
    }
};
struct DummyRobot {
    enum {DEFAULT_COMMAND_MODE=2, COMMAND_STREAM=5};
    int commandMode=COMMAND_STREAM;
    bool isEnabled=true;
    const Joints REST_POSE={{0,-75,180,0,0,0}};
    Joints initPose=REST_POSE, currentJoints=REST_POSE, targetJoints=REST_POSE;
    Joints dynamicJointSpeeds={{.5f,.5f,.5f,1.5f,1.5f,1.5f}};
    stream::Controller streamCtrl;
    int streamFault=0;
    unsigned streamAccepted=0, streamRejected=0, streamWatchdog=0;
    unsigned streamClamped=0,streamTickUs=0,modeChanges=0;
    Motor motors[7]; Motor* motorJ[7]{};
    DummyRobot(){
        for(int j=1;j<=6;++j) motorJ[j]=&motors[j];
        motors[6].reduction=1;
    }
    void SetCommandMode(int m){assert(!critical); ++modeChanges; commandMode=m;}
    void MoveJoints(Joints _joints);
    void StreamTick();
};
namespace DOF6Kinematic { using Joint6D_t = Joints; }
"""

TESTS = r"""
static const Joints rest={{0,-75,180,0,0,0}};
static const float lo[]={-170,-75,35,-180,-120,-720},hi[]={170,90,180,180,120,720};
void same(const Joints &a, const Joints &b) {
    assert(std::memcmp(a.a,b.a,sizeof(a.a))==0);
}
void checkedTick(DummyRobot &r, bool stale=false){
    for(int i=1;i<=6;i++) r.motors[i].lastReplyUs=now-(stale?30000:900);
    r.StreamTick();
    assert(!critical);
    now+=5000;
}
void start(DummyRobot &r,float catchUp,float q1){
    now=50000;
    r.currentJoints.a[0]=q1;
    r.streamCtrl.SetLimits(lo,hi);
    stream::Config cfg;
    cfg.timeoutUs=250000; cfg.maxVel=5; cfg.maxAcc=20; cfg.catchUp=catchUp;
    assert(r.streamCtrl.Begin(r.currentJoints.a,now,cfg));
    stream::Command c{};
    c.seq=1;
    std::copy_n(r.currentJoints.a,6,c.q);
    assert(r.streamCtrl.Submit(c,now));
    checkedTick(r);
}
void exitStream(float catchUp,float q1,bool atRest) {
    DummyRobot r;
    start(r,catchUp,q1);
    assert(r.commandMode==r.COMMAND_STREAM && r.isEnabled);
    for (int k=0;k<4;k++)checkedTick(r);
    const Joints running=r.dynamicJointSpeeds;
    assert(std::fabs(running.a[0] - catchUp*50.f/360.f)<1e-6);
    r.streamCtrl.RequestStop();
    checkedTick(r);
    assert(r.streamCtrl.GetState()==stream::STATE_IDLE && !r.streamFault);
    same(r.dynamicJointSpeeds,running);
    const auto goal=r.targetJoints;
    checkedTick(r);
    assert(r.isEnabled && r.commandMode==r.DEFAULT_COMMAND_MODE && r.modeChanges==1);
    assert(r.streamAccepted==1 && r.streamRejected==0 && r.streamClamped==0);
    same(r.targetJoints,goal);
    same(goal,r.currentJoints);
    for(int i=0;i<6;++i){
        float expected=atRest?std::min(running.a[i],i<3?.5f:1.5f):running.a[i];
        assert(r.dynamicJointSpeeds.a[i]==expected);
        assert(r.motors[i+1].writes==7 && r.motors[i+1].cap==expected);
        assert(r.motors[i+1].q==goal.a[i]-rest.a[i]);
    }
}
void badOrNonRestSamples(){
    for(int j=0;j<6;++j){
        for(float b:{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),
                     -std::numeric_limits<float>::infinity(),-1.f,0.f}){
            Joints x={{.69444f,.69444f,.69444f,1.f,1.f,.01389f}};
            x.a[j]=b;
            auto original=x;
            rest_hold::limitSpeeds(rest.a,rest.a,x.a);
            same(x,original);
        }
        for(float delta:{.011f,-.011f,std::numeric_limits<float>::quiet_NaN(),
                          std::numeric_limits<float>::infinity()}){
            auto q=rest;
            q.a[j]+=delta;
            Joints x={{.69444f,.69444f,.69444f,2.f,2.f,.01389f}};
            auto original=x;
            rest_hold::limitSpeeds(q.a,rest.a,x.a);
            same(x,original);
        }
    }
}
void guardOutsideNormalCompletion(){
    DummyRobot r;
    start(r,5,0);
    auto held=r.dynamicJointSpeeds;
    checkedTick(r,true);
    assert(r.streamCtrl.GetState()==stream::STATE_HALTED && r.streamFault==stream::FAULT_MOTOR_STALE);
    assert(r.commandMode==r.COMMAND_STREAM && !r.modeChanges);
    r.streamCtrl.RequestStop();
    checkedTick(r);
    assert(r.streamFault==stream::FAULT_MOTOR_STALE);
    same(held,r.dynamicJointSpeeds);
}
void randomCaps(){
    std::mt19937 gen(499);
    std::uniform_real_distribution<float> speed(.001f, 4.f);
    for(int n=0;n<10000;n++){
        Joints s{};
        for(auto &x:s.a)x=speed(gen);
        auto initial=s;
        rest_hold::limitSpeeds(rest.a,rest.a,s.a);
        for(int j=0;j<6;++j)assert(s.a[j]==std::min(initial.a[j],j<3?.5f:1.5f));
        auto reduced=s;
        rest_hold::limitSpeeds(rest.a,rest.a,s.a);
        same(s,reduced);
    }
}
int main(){
    for(float v:{1.f,3.f,3.6f,5.f,8.f,18.f,20.f}){
        exitStream(v,0,true);
        exitStream(v,.00007f,true);
        exitStream(v,-.0099f,true);
        exitStream(v,.0102f,false);
        exitStream(v,1.f,false);
    }
    badOrNonRestSamples();
    guardOutsideNormalCompletion();
    randomCaps();
    std::puts("PASS actual StreamTick and MoveJoints, 35 transitions, fault, invalid data, 10000 cap sets");
}
"""


def extract(text, signature):
    start = text.index(signature)
    return text[start:text.index('\n}',start)+2]


def test_resting_transition():
    text = SOURCE.read_text(encoding='utf8')
    source = HARNESS + '\n' + extract(text,'void DummyRobot::MoveJoints(')
    source += '\n' + extract(text,'void DummyRobot::StreamTick()') + TESTS
    with tempfile.TemporaryDirectory() as d:
        cpp = Path(d)/'rest_handoff.cpp'
        cpp.write_text(source,encoding='utf8')
        for option in ('-O2','-Ofast'):
            exe = Path(d)/('test'+option+'.exe')
            subprocess.run([os.getenv('HOST_CXX','g++'),'-std=c++17',option,'-static',
                            '-I',str(ROOT/'Robot'),str(cpp),str(ROOT/'Robot/instances/stream_controller.cpp'),
                            '-o',str(exe)],check=True,timeout=90)
            subprocess.run([str(exe)],check=True,timeout=10)


if __name__ == '__main__':
    test_resting_transition()
