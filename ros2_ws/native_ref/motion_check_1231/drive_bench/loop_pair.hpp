// Never booted. Linked only to the non-bootable Cortex-M3 test fixture.
// All memory and feedback are internal to the CPU emulator.
#if !defined(DRIVER_MODEL_M3) || !defined(CPU_FIXTURE_ONLY)
#error This is a software test only
#endif
struct AuditPort {
    int32_t active=0, axis=0, clock=0, last=0, acknowledged=0, actual=0;
    int32_t requested=0, running=0, status=0, peak=0;
    int32_t demand=0, nonzero=0, powerMock=0, accepted=0, refused=0;
    int32_t alarm=0, triggerTick=-1, firstSleep=-1, nonzeroAfter=0;
    int32_t quantizedTarget=0, configured=0, scenarioId=0;
};
extern "C" {AuditPort desk_port;}
static isolation::Monitor latch;
static constexpr int orientation[]={1,-1,1,-1,-1,1};
static constexpr int reduction[]={50,50,50,50,50,1};
static constexpr float originDeg[]={0,-75,180,0,0,0};
static bool linked=false;
static bool muted=false;
static int blockedJoint=-1;
static bool fixtureLock=false;
static constexpr float ceiling[]={50.f/360,.5f,.5f,50.f/360,50.f/360,1.f/360};
static void fillTrace(){
    auto& d=desk_port;
    d.clock=tick;
    d.actual=int(sensor.angleData.rectifiedAngle)-neutral;
    d.requested=motor.controller->requestMode;
    d.running=motor.controller->modeRunning;
    d.status=motor.controller->state;
    d.demand=sink.last;
    d.powerMock=sink.kind;
    d.refused=latch.blocked;
    d.alarm=static_cast<int>(latch.latched);
    d.quantizedTarget=lastGoal-neutral;
}
extern "C" __attribute__((used)) int fixture_begin(int idx,int profile,int condition) {
    if(linked||idx<0||idx>5||profile!=(idx<3?42:35)||condition<0||condition>6)return -1;
    auto& d=desk_port;
    d.axis=idx+1;d.scenarioId=condition;
    const int accel[]={75,50,100,100,100,100};
    setup(profile,fixture[idx].initial,false,accel[idx]);
    boardConfig.canNodeId=idx+1;
    // A simulated *mechanically restrained bench*, no connected hardware.
    fixtureLock=(condition==3 || condition==5);
    if(condition==1)blockedJoint=1;
    if(condition==2)blockedJoint=5;
    if(condition==6)blockedJoint=3;
    latch.permitInFixture=true;
    if(!latch.begin(0,true))return -3;
    linked=true;
    simulatedSwitch(true);
    many(100);
    d.configured=1;
    fillTrace();
    return 1;
}
static void applyFixtureVeto(){
    if(latch.valid())return;
    auto& d=desk_port;
    if(d.triggerTick<0)d.triggerTick=tick;
    if(fixtureLock&&!muted){
        motor.controller->SetDisable(true);
        muted=true;
    }
}
extern "C" __attribute__((used)) int fixture_advance(uint32_t virtualAngleBits,uint32_t capBits,uint32_t hasFrame){
    if(!linked||hasFrame>1||tick>600000)return -1;
    auto& d=desk_port;
    const int a=d.axis-1;
    if(hasFrame){
        float virtualAngle,cap;
        std::memcpy(&virtualAngle,&virtualAngleBits,sizeof(virtualAngle));
        std::memcpy(&cap,&capBits,sizeof(cap));
        if(!isolation::Monitor::finite(virtualAngle) || !isolation::Monitor::finite(cap))return -2;
        const float delta=virtualAngle-originDeg[a];
        // No other starting pose or arbitrary goals. Only the fixed reference interval.
        const float v0=float(fixture[a].initial)*360.f*orientation[a]/(reduction[a]*steps);
        const float rev=delta*orientation[a]/360.f*float(reduction[a]);
        if((v0>0?delta<-.0001f||delta>v0+.0001f:delta>.0001f||delta<v0-.0001f)
            || !(cap>0) || cap>ceiling[a] || (a==1||a==2 ? delta!=0.f:false))return -3;
        if(latch.observeReference(tick,rev,cap,ceiling[a])){
            std::memcpy(RxData,&rev,4);std::memcpy(RxData+4,&cap,4);
            lastGoal=neutral+int(rev*steps);
            positionSeen=true;
            OnCanCmd(7,RxData,sizeof(RxData));
            ++d.accepted;
            d.acknowledged=recordedAck;
            d.last=receivedEncoder;
        }
    }
    for(int k=0;k<100;++k){
        latch.checkTime(tick);
        applyFixtureVeto();
        if(a!=blockedJoint && tick>101 && positionSeen && !muted){
            // Ideal follower, one internal planner tick of lag. No mass/torque inference.
            const int count=motor.motionPlanner.positionTracker.go_location;
            if(count<1 || count>=steps)return -5;
            sensor.angleData.rectifiedAngle=uint16_t(count);
        }
        tickOnce();
        d.peak=higher(d.peak,absolute(motor.motionPlanner.positionTracker.go_velocity));
        if(sink.last)d.nonzero++;
        if(!latch.valid()){
            if(sink.kind==2&&d.firstSleep<0)d.firstSleep=tick-1;
            if(sink.last && tick-1>d.triggerTick)d.nonzeroAfter++;
        }
    }
    if(observation.unexpected_io)return -4;
    fillTrace();
    return 1;
}
