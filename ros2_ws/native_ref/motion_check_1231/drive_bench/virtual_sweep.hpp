// Test-only: replay of the exact approved-start virtual targets recorded by the REF shadow.
// The fixed 20 kHz input is a synthetic interpolation, not a plant or torque model.
#if !defined(CPU_FIXTURE_ONLY)
#error No standalone target
#endif

struct SweepResult {
    int32_t axis=0, feedback_mode=0, samples=0, ticks=0;
    int32_t first_error=0, first_ack=-1, early_flags=0, false_done=0;
    int32_t worst_error=0, last_error=0, final_mode=0, final_state=0;
    int32_t peak_demand=0, peak_speed=0, first_nonzero=-1;
    int32_t command_accepted=0, real_io=0, missing_commands=0;
    int32_t mock_inhibit=0,after_first_tick=0,first_sleep_tick=-1,nonzero_after_sleep=0;
    int32_t rejected=0, fault=0, first_fault=-1, active_after_inhibit=0;
    int32_t final_goal=0, disagree_after_finish=0, first_entry=0, trailing_position_frames=0;
};
extern "C" { SweepResult sweep_result; }



extern "C" __attribute__((used)) int sweep(uint32_t index,uint32_t condition,uint32_t variant) {
    if(index>=6 || condition>7 || (variant!=35&&variant!=42))return -1;
    if(variant!=(index<3?42u:35u))return -2;
    // Conditions 5..7 replay the identical 2..4 faults on a mechanically
    // fixed, nonphysical fixture. No assumption of safe torque removal on a real arm.
    const bool restraint_simulated=(condition>=5);
    const unsigned event=restraint_simulated?condition-3:condition;
    const auto &row=fixture[index];
    auto &summary=sweep_result;
    summary.axis=int(index)+1;summary.feedback_mode=condition;
    const int a[]={75,50,100,100,100,100};
    setup(int(variant),row.initial,false,a[index]);
    boardConfig.canNodeId=index+1;
    isolation::Monitor gate{};
    gate.permitInFixture=true;
    if(!gate.begin(0,true))return -3;
    simulatedSwitch(true);
    many(100); // nominal 5 ms between the virtual requests
    summary.first_entry=motor.controller->modeRunning;
    for(int frame=0;frame<369;frame++){
        const auto &entry=row.input[frame];
        const bool drop=(event==2 && frame>=90);
        if(event==3 && frame==90){gate.close();simulatedSwitch(false);}
        if(event==4 && frame==90)gate.begin(tick,true);
        if(!drop && gate.observeReference(tick,entry.target,row.cap,row.cap)){
            std::memcpy(RxData,&entry.target,4);
            std::memcpy(RxData+4,&row.cap,4);
            OnCanCmd(7,RxData,sizeof(RxData));
            ++summary.command_accepted;
            lastGoal=neutral+int(entry.target*steps);
            positionSeen=true;
            if(recordedAck==1 && lastGoal!=int(sensor.angleData.rectifiedAngle))++summary.early_flags;
            if(frame==0){
                summary.first_error=absolute(lastGoal-startSensor);
                summary.first_ack=recordedAck;
            }
            if(frame>=90)++summary.trailing_position_frames;
        }
        if(drop)++summary.missing_commands;
        for(int k=0;k<100;k++){
            gate.checkTime(tick);
            const bool frozen=event==1 || (event>=2 && frame>=90);
            if(!frozen && frame<368){
                const int prior=entry.encoder;
                const int next=row.input[frame+1].encoder;
                const int enc=prior+((next-prior)*(k+1)+(next>=prior?50:-50))/100;
                sensor.angleData.rectifiedAngle=(uint16_t)(neutral+enc);
            }
            if(!gate.valid() && summary.first_fault<0){
                summary.first_fault=tick;
                if(restraint_simulated){
                    // Pure CPU fixture only. Observe the unmodified controller's
                    // response without overwriting or masking the measured sink.
                    motor.controller->SetDisable(true);
                    summary.mock_inhibit=1;
                }
            }
            tickOnce();
            if(!gate.valid()){
                if(sink.kind==2 && summary.first_sleep_tick<0)summary.first_sleep_tick=tick-1;
                if(sink.last){
                    ++summary.active_after_inhibit;
                    if(tick-1>summary.first_fault)++summary.after_first_tick;
                    if(summary.first_sleep_tick>=0)++summary.nonzero_after_sleep;
                }
            }
            summary.peak_demand=higher(summary.peak_demand,absolute(sink.last));
            summary.peak_speed=higher(summary.peak_speed,absolute(motor.motionPlanner.positionTracker.go_velocity));
            if(sink.last && summary.first_nonzero<0)summary.first_nonzero=tick-1;
        }
        const int error=absolute(lastGoal-int(sensor.angleData.rectifiedAngle));
        summary.worst_error=higher(summary.worst_error,error);
        summary.last_error=error;
        if(motor.controller->state==Motor::STATE_FINISH && error>0)++summary.disagree_after_finish;

        if(motor.controller->state==Motor::STATE_FINISH && error>row.allowed_error)++summary.false_done;
        ++summary.samples;
    }
    summary.ticks=tick;
    summary.final_mode=motor.controller->modeRunning;
    summary.final_state=motor.controller->state;
    summary.real_io=observation.unexpected_io;
    summary.rejected=gate.blocked;
    summary.fault=int(gate.latched);
    summary.final_goal=lastGoal-neutral;
    return summary.real_io==0?1:-8;
}
