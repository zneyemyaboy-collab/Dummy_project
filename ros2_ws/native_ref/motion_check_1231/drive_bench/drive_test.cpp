// Fixed experiments only. There is no port, raw packet input or motor output.
// The motor and its message handler are compiled directly from the project.
#include "sandbox.hpp"
#ifndef DRIVER_MODEL_M3
#include <cstdio>
#include <cstdlib>
#endif
#include <cmath>
#include <cstdint>

extern "C" {
BoardConfig_t boardConfig{};
}
Motor motor;
EncoderCalibrator encoderCalibrator{};
alignas(4) uint8_t RxData[8]{};
CAN_TxHeaderTypeDef txHeader{};
static constexpr int steps=51200;
static constexpr int neutral=25600;
static constexpr int rate=20000;
static constexpr int t_ms=20;
static constexpr int no_event=-1;

struct Sensor final: EncoderBase {
    bool valid=true;
    bool Init() override {return true;}
    uint16_t UpdateAngle() override {return angleData.rectifiedAngle;}
    bool IsCalibrated() override {return valid;}
} sensor;

struct Sink final: DriverBase {
    // Store only the virtual request, never drive any pin or host API.
    int last=0;
    int kind=0;
    void Init() override{}
    void SetFocCurrentVector(uint32_t,int32_t current) override { kind=1;last=current; }
    void Sleep() override { kind=2;last=0; }
    void Brake() override { kind=3;last=0; }
    void SetTwoCoilsCurrent(uint16_t,uint16_t) override{}
} sink;

struct Observation {
    int32_t code=0;
    int32_t profile=0, scenario=0, lead_ticks=0, tick=0;
    int32_t mode_pre=0, mode_request=0, mode_first=0, mode_enter=0, mode_final=0;
    int32_t first_position_tick=no_event, first_current_tick=no_event, first_finish_tick=no_event;
    int32_t velocity_before_peak=0, demand_before_peak=0, demand_after_peak=0;
    int32_t peak_planner_speed=0, command_peak=0;
    int32_t n_nonzero=0, nonzero_before=0, nonzero_after=0;
    int32_t observed_finish_with_error=0, feedback_error_at_finish=0;
    int32_t reply_before_first_tick=no_event, status_after_first_tick=no_event;
    int32_t status_final=0, remaining_demand=0, pending_velocity=0;
    int32_t feedback_records=0, unexpected_io=0, last_goal=0;
    int32_t enable_after_stop=0, first_sleep_after_stop=no_event;
    int32_t fixed_encoder=1, output_at_120ms=0, output_at_250ms=0, output_at_1000ms=0;
    int32_t mode_at_120ms=0, mode_at_250ms=0, mode_at_1000ms=0;
    int32_t virtual_outputs=0, real_shift=0;
    int32_t configured_kp=0, stall_enabled=0, previous_speed=0;
    int32_t active_after_stop=0;
    int32_t first_zero_after_stop=no_event;
};
extern "C" { Observation observation; }

static int tick=0, recordedAck=-1, lastGoal=0, startSensor=0;
static int receivedEncoder=0;
static bool positionSeen=false;
static int absolute(int n){return n>=0?n:-n;}
static int higher(int a,int b){return a>b?a:b;}

void HAL_NVIC_SystemReset(){++observation.unexpected_io;}
void CAN_Send(CAN_TxHeaderTypeDef* h,uint8_t* data){
    if(h->StdId!=((boardConfig.canNodeId<<7)|0x23u))++observation.unexpected_io;
    recordedAck=data[4];
    float pos=0;std::memcpy(&pos,data,4);
    receivedEncoder=int(std::lround(pos*float(steps)));
    ++observation.feedback_records;
}
static void setup(int variant,int start_count,bool protect,int acceleration10) {
    boardConfig.canNodeId=variant==35?6:1;
    boardConfig.currentLimit=1000;
    boardConfig.velocityLimit=30*steps;
    boardConfig.velocityAcc=100*steps;
    boardConfig.encoderHomeOffset=neutral;
    boardConfig.enableMotorOnBoot=false;
    boardConfig.enableStallProtect=protect;
    boardConfig.defaultMode=Motor::MODE_COMMAND_POSITION;
    motor.config.motionParams.encoderHomeOffset=neutral;
    motor.config.motionParams.ratedVelocity=boardConfig.velocityLimit;
    motor.config.motionParams.ratedCurrent=boardConfig.currentLimit;
    motor.config.motionParams.ratedVelocityAcc=boardConfig.velocityAcc;
    motor.motionPlanner.velocityTracker.SetVelocityAcc(boardConfig.velocityAcc);
    motor.motionPlanner.positionTracker.SetVelocityAcc(boardConfig.velocityAcc);
    auto& c=motor.config.ctrlParams;
    c.dce.kp=variant==35?195:200;
    c.dce.kv=80;c.dce.ki=300;c.dce.kd=250;
    c.stallProtectSwitch=protect;
    observation.configured_kp=c.dce.kp;observation.stall_enabled=protect;
    motor.AttachEncoder(&sensor);motor.AttachDriver(&sink);
    motor.controller->Init();
    startSensor=neutral+start_count;
    sensor.angleData.rectifiedAngle=(uint16_t)startSensor;
    motor.Tick20kHz();
    motor.Tick20kHz();
    if(motor.controller->modeRunning!=Motor::MODE_STOP||sink.kind!=2)++observation.unexpected_io;
    // Test fixture applies the same motion acceleration as the REF low profile.
    const int a=steps*acceleration10/10;
    motor.config.motionParams.ratedVelocityAcc=a;
    motor.motionPlanner.positionTracker.SetVelocityAcc(a);
    motor.motionPlanner.velocityTracker.SetVelocityAcc(a);
}
static void simulatedSwitch(bool state){
    const uint32_t v=state;
    std::memset(RxData,0,sizeof(RxData));std::memcpy(RxData,&v,4);
    OnCanCmd(1,RxData,sizeof(RxData));
}
static void simulatedPoint(int goal,float cap){
    // Exact same IEEE-754 test input on both CPUs. An optimized reciprocal
    // can change this synthetic zero-error fixture by one internal count.
    const float rev=goal==0 ? 0.f : (goal==-1218?-0x1.85c29p-6f:-0x1.1d8a3ep-2f);
    if(int(rev*steps)!=goal){++observation.unexpected_io;return;}
    std::memcpy(RxData,&rev,4);std::memcpy(RxData+4,&cap,4);
    lastGoal=neutral+int(rev*steps);
    OnCanCmd(7,RxData,sizeof(RxData));
    if(!positionSeen){
        observation.reply_before_first_tick=recordedAck;
        observation.first_position_tick=tick;
    }
    positionSeen=true;
}
static void tickOnce(){
    motor.Tick20kHz();
    auto* c=motor.controller;
    auto& r=observation;
    const int current=absolute(sink.last);
    if(tick==0) r.mode_first=c->modeRunning;
    if(sink.kind==1)++r.virtual_outputs;
    if(current){
        if(r.first_current_tick==no_event)r.first_current_tick=tick;
        ++r.n_nonzero;
    }
    if(!positionSeen){
        r.velocity_before_peak=higher(r.velocity_before_peak,absolute(motor.motionPlanner.velocityTracker.goVelocity));
        r.demand_before_peak=higher(r.demand_before_peak,current);
        if(current)++r.nonzero_before;
    }else{
        r.demand_after_peak=higher(r.demand_after_peak,current);
        if(current)++r.nonzero_after;
        r.peak_planner_speed=higher(r.peak_planner_speed,absolute(motor.motionPlanner.positionTracker.go_velocity));
        if(tick==r.first_position_tick)r.status_after_first_tick=c->state;
        if(c->state==Motor::STATE_FINISH && c->modeRunning==Motor::MODE_COMMAND_POSITION){
            const int err=absolute((int)sensor.angleData.rectifiedAngle-lastGoal);
            if(r.first_finish_tick==no_event){r.first_finish_tick=tick;r.feedback_error_at_finish=err;}
            if(err>0)++r.observed_finish_with_error;
        }
        const int elapsed=tick+1-r.first_position_tick;
        if(elapsed==120*t_ms){r.output_at_120ms=sink.last;r.mode_at_120ms=c->modeRunning;}
        if(elapsed==250*t_ms){r.output_at_250ms=sink.last;r.mode_at_250ms=c->modeRunning;}
        if(elapsed==1000*t_ms){r.output_at_1000ms=sink.last;r.mode_at_1000ms=c->modeRunning;}
    }
    r.command_peak=higher(r.command_peak,current);
    ++tick;
}
static void many(int n){while(n-->0)tickOnce();}
static void end(){
    auto& r=observation;
    r.mode_final=motor.controller->modeRunning;
    r.status_final=motor.controller->state;
    r.remaining_demand=sink.last;
    r.pending_velocity=motor.motionPlanner.velocityTracker.goVelocity;
    r.last_goal=lastGoal-neutral;
    r.tick=tick;
    r.real_shift=(int)sensor.angleData.rectifiedAngle-startSensor;
    if(encoderCalibrator.isTriggered||boardConfig.configStatus==CONFIG_COMMIT)++r.unexpected_io;
    r.code=r.unexpected_io==0?1:-1;
}
static void stopAtLockedSensor(bool late){
    simulatedSwitch(false);
    for(int i=0;i<120*t_ms;i++) {
        if(late && i==4)simulatedPoint(0,1.f/360.f);
        tickOnce();
        if(sink.kind==2 && observation.first_sleep_after_stop<0)observation.first_sleep_after_stop=i;
        if(!sink.last && observation.first_zero_after_stop<0)observation.first_zero_after_stop=i;
        if(sink.last)++observation.active_after_stop;
        if(late&&i>=4&&observation.first_sleep_after_stop>=0&&motor.controller->modeRunning==Motor::MODE_COMMAND_POSITION)observation.enable_after_stop=1;
    }
}

// No arbitrary frame or command input. Only bounded, predefined software scenarios.
extern "C" __attribute__((used)) int scenario(uint32_t which,uint32_t gap,uint32_t variant){
    if((variant!=35 && variant!=42)||which>15 || gap>2000)return -1;
    observation.profile=variant;
    observation.scenario=which;
    observation.lead_ticks=gap;
    const int initial=(which==12 || which==13)?(variant==35?27:-4):(variant==35?-1218:-14277); // frozen feedback from two recorded examples
    setup(variant,initial,which==9||which==15,variant==35?100:75);
    if(which==1 || which==2){
        // A prior velocity target, then a real stop transition with no further velocity update.
        const int old=(which==1?1:-1)*steps/10;
        motor.controller->SetVelocitySetPoint(old);
        observation.previous_speed=old;
        simulatedSwitch(true);
        many(400);
        simulatedSwitch(false);many(50);
        tick=0;
        observation.n_nonzero=0;observation.virtual_outputs=0;
        observation.first_current_tick=no_event;observation.demand_before_peak=0;
        observation.velocity_before_peak=0;observation.nonzero_before=0;observation.command_peak=0;
    }
    observation.mode_pre=motor.controller->modeRunning;
    if(which==10)sensor.valid=false;
    if(which!=3 && which!=11)simulatedSwitch(true);
    observation.mode_request=motor.controller->requestMode;
    many(gap);
    observation.mode_enter=motor.controller->modeRunning;
    if(which!=11){
        const int goal=which==0||which==1||which==2||which==8 ? initial:0;
        const float cap=which==12?(variant==35?1.5f:.5f):(variant==35?1.f/360.f:50.f/360.f);
        simulatedPoint(goal,cap);
        if(which==4||which==5||which==6||which==7||which==9||which==10){
            many(1200*t_ms);
            if(which==5 || which==6)stopAtLockedSensor(which==6);
            if(which==7){ simulatedPoint(initial,cap); many(80); }
        }else if(which==14||which==15){many(3000*t_ms);}
        else if(which==12||which==13){many(600*t_ms);}
        else if(which==8) {
            many(300);simulatedSwitch(true);many(50);
        }else if(which==3){many(120*t_ms);}
        else many(400);
    }else many(1000);
    end();
    return observation.code;
}
#include "monitor.hpp"
#include "trace_data.hpp"
#include "virtual_sweep.hpp"
#ifdef DRIVER_MODEL_M3
#include "loop_pair.hpp"
#endif
#ifndef DRIVER_MODEL_M3
int main(int argc,char** argv){
    if(argc==5 && std::strcmp(argv[1],"sweep")==0){
        if(sweep(std::atoi(argv[2]),std::atoi(argv[3]),std::atoi(argv[4]))!=1)return 5;
        const int32_t* v=reinterpret_cast<const int32_t*>(&sweep_result);
        for(unsigned i=0;i<sizeof(SweepResult)/4;++i)
            std::printf("%d%c",v[i],i+1==sizeof(SweepResult)/4?'\n':' ');
        return 0;
    }
    if(argc!=4)return 3;
    if(scenario(std::atoi(argv[1]),std::atoi(argv[2]),std::atoi(argv[3]))!=1)return 4;
    const int32_t* begin=reinterpret_cast<const int32_t*>(&observation);
    for(unsigned i=0;i<sizeof(Observation)/sizeof(int32_t);i++)
        std::printf("%d%c",begin[i],i+1==sizeof(Observation)/sizeof(int32_t)?'\n':' ');
    return 0;
}
#endif
