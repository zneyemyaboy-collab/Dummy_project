
// REF lab build: a fixed 200 Hz virtual output replaces the motion dispatch.
// The physical enable flag is intentionally never asserted in this image.
ref_lab::Sample DummyRobot::ReturnSample() const
{
    ref_lab::Sample s{};
    s.now = StreamClockUs();
    s.awake = standbyPower.status() == StandbyPower::Awake;
    s.idle = !isEnabled && commandMode == DEFAULT_COMMAND_MODE &&
             streamCtrl.GetState() == stream::STATE_IDLE;
    s.telemetryOK = streamCtrl.GetFault() == stream::FAULT_NONE &&
                    !streamFault && !streamWatchdog && !streamClamped;
    s.finished = jointsStateFlag;
    s.bad = idle_can::diag.invalidRx;
    const CAN_context* bus = get_can_ctx(hcan);
    s.telemetryOK = s.telemetryOK && bus;
    s.busErrors = bus ? bus->unexpected_errors : 0u;
    for (unsigned i = 0; i < 6; i++)
    {
        const auto* motor = motorJ[i+1];
        const auto& axis = idle_can::diag.axis[i];
        s.age[i] = axis.age(s.now, motor->lastReplyUs);
        s.replies[i] = axis.replies;
        s.episodes[i] = axis.staleEpisodes;
        s.measured[i] = currentJoints.a[i];
        s.target[i] = targetJoints.a[i];
        s.speed[i] = dynamicJointSpeeds.a[i];
        s.gearing[i] = motor->reduction;
        const bool inverted = i==1 || i==3 || i==4;
        if (motor->nodeID != i+1 || motor->inverseDirection != inverted ||
            motor->angleLimitMin != ref_lab::lower[i] || motor->angleLimitMax != ref_lab::upper[i] ||
            initPose.a[i] != ref_lab::rest[i] || REST_POSE.a[i] != ref_lab::rest[i])
            s.telemetryOK = false;
    }
    return s;
}

void DummyRobot::ReturnTick()
{
    taskENTER_CRITICAL();
    const auto s = ReturnSample();
    ref_lab::shadow.tick(s);
    taskEXIT_CRITICAL();
}

void DummyRobot::SetEnable(bool _enable)
{
    taskENTER_CRITICAL();
    if (_enable)
        ref_lab::shadow.request(ReturnSample(), true);
    else
        ref_lab::shadow.cancel();
    taskEXIT_CRITICAL();
}

static void RejectBenchConflict()
{
    taskENTER_CRITICAL();
    ref_lab::shadow.conflict();
    taskEXIT_CRITICAL();
}
