#include "communication.hpp"
#include "dummy_robot.h"
#include "instances/stream_clock.h"
#include "FreeRTOS.h"
#include "task.h"

inline float AbsMaxOf6(DOF6Kinematic::Joint6D_t _joints, uint8_t &_index)
{
    float max = -1;
    for (uint8_t i = 0; i < 6; i++)
    {
        if (abs(_joints.a[i]) > max)
        {
            max = abs(_joints.a[i]);
            _index = i;
        }
    }

    return max;
}


DummyRobot::DummyRobot(CAN_HandleTypeDef* _hcan) :
    hcan(_hcan)
{
    motorJ[ALL] = new CtrlStepMotor(_hcan, 0, false, 1, -180, 180);
    // 以下常量按机械臂实际刷的 DummyShare/Core-STM32F4-fw_inverse3_v3.bin 反汇编核对（2026-10-23）
    motorJ[1] = new CtrlStepMotor(_hcan, 1, false, 50, -170, 170);
    motorJ[2] = new CtrlStepMotor(_hcan, 2, true, 50, -75, 90);
    motorJ[3] = new CtrlStepMotor(_hcan, 3, false, 50, 35, 180);
    motorJ[4] = new CtrlStepMotor(_hcan, 4, true, 50, -180, 180);
    motorJ[5] = new CtrlStepMotor(_hcan, 5, true, 50, -120, 120);
    motorJ[6] = new CtrlStepMotor(_hcan, 6, false, 1, -720, 720);
    hand = new DummyHand(_hcan, 7);

    dof6Solver = new DOF6Kinematic(0.134f, 0.035f, 0.146f, 0.117f, 0.052f, 0.0625f);
}


DummyRobot::~DummyRobot()
{
    for (int j = 0; j <= 6; j++)
        delete motorJ[j];

    delete hand;
    delete dof6Solver;
}


void DummyRobot::Init()
{
    SetCommandMode(DEFAULT_COMMAND_MODE);
    SetJointSpeed(DEFAULT_JOINT_SPEED);

    StreamClockInit();
    float minDeg[stream::kJoints], maxDeg[stream::kJoints];
    for (int j = 1; j <= 6; j++)
    {
        minDeg[j - 1] = motorJ[j]->angleLimitMin;
        maxDeg[j - 1] = motorJ[j]->angleLimitMax;
    }
    streamCtrl.SetLimits(minDeg, maxDeg);
}


void DummyRobot::Reboot()
{
    motorJ[ALL]->Reboot();
    osDelay(500); // waiting for all joints done
    HAL_NVIC_SystemReset();
}

void DummyRobot::MoveJoints(DOF6Kinematic::Joint6D_t _joints)
{
    for (int j = 1; j <= 6; j++)
    {
        motorJ[j]->SetAngleWithVelocityLimit(_joints.a[j - 1] - initPose.a[j - 1],
                                             dynamicJointSpeeds.a[j - 1]);
    }
}


bool DummyRobot::MoveJ(float _j1, float _j2, float _j3, float _j4, float _j5, float _j6)
{
    // 流式模式下目标只能来自 stream_exchange
    if (commandMode == COMMAND_STREAM)
        return false;

    DOF6Kinematic::Joint6D_t targetJointsTmp(_j1, _j2, _j3, _j4, _j5, _j6);
    bool valid = true;

    for (int j = 1; j <= 6; j++)
    {
        if (targetJointsTmp.a[j - 1] > motorJ[j]->angleLimitMax ||
            targetJointsTmp.a[j - 1] < motorJ[j]->angleLimitMin)
            valid = false;
    }

    if (valid)
    {
        DOF6Kinematic::Joint6D_t deltaJoints = targetJointsTmp - currentJoints;
        uint8_t index;
        float maxAngle = AbsMaxOf6(deltaJoints, index);
        float time = maxAngle * (float) (motorJ[index + 1]->reduction) / jointSpeed;
        for (int j = 1; j <= 6; j++)
        {
            dynamicJointSpeeds.a[j - 1] =
                abs(deltaJoints.a[j - 1] * (float) (motorJ[j]->reduction) / time * 0.1f); //0~10r/s
        }

        jointsStateFlag = 0;
        targetJoints = targetJointsTmp;

        return true;
    }

    return false;
}


bool DummyRobot::MoveL(float _x, float _y, float _z, float _a, float _b, float _c)
{
    DOF6Kinematic::Pose6D_t pose6D(_x, _y, _z, _a, _b, _c);
    DOF6Kinematic::IKSolves_t ikSolves{};
    DOF6Kinematic::Joint6D_t lastJoint6D{};

    dof6Solver->SolveIK(pose6D, lastJoint6D, ikSolves);

    bool valid[8];
    int validCnt = 0;

    for (int i = 0; i < 8; i++)
    {
        valid[i] = true;

        for (int j = 1; j <= 6; j++)
        {
            if (ikSolves.config[i].a[j - 1] > motorJ[j]->angleLimitMax ||
                ikSolves.config[i].a[j - 1] < motorJ[j]->angleLimitMin)
            {
                valid[i] = false;
                continue;
            }
        }

        if (valid[i]) validCnt++;
    }

    if (validCnt)
    {
        float min = 1000;
        uint8_t indexConfig = 0, indexJoint = 0;
        for (int i = 0; i < 8; i++)
        {
            if (valid[i])
            {
                for (int j = 0; j < 6; j++)
                    lastJoint6D.a[j] = ikSolves.config[i].a[j];
                DOF6Kinematic::Joint6D_t tmp = currentJoints - lastJoint6D;
                float maxAngle = AbsMaxOf6(tmp, indexJoint);
                if (maxAngle < min)
                {
                    min = maxAngle;
                    indexConfig = i;
                }
            }
        }

        return MoveJ(ikSolves.config[indexConfig].a[0], ikSolves.config[indexConfig].a[1],
                     ikSolves.config[indexConfig].a[2], ikSolves.config[indexConfig].a[3],
                     ikSolves.config[indexConfig].a[4], ikSolves.config[indexConfig].a[5]);
    }

    return false;
}

void DummyRobot::UpdateJointAngles()
{
    motorJ[ALL]->UpdateAngle();
}


void DummyRobot::UpdateJointAnglesCallback()
{
    for (int i = 1; i <= 6; i++)
    {
        currentJoints.a[i - 1] = motorJ[i]->angle + initPose.a[i - 1];

        if (motorJ[i]->state == CtrlStepMotor::FINISH)
            jointsStateFlag |= (1 << i);
        else
            jointsStateFlag &= ~(1 << i);
    }
}


void DummyRobot::SetJointSpeed(float _speed)
{
    if (_speed < 0)_speed = 0;
    else if (_speed > 100) _speed = 100;

    jointSpeed = _speed * jointSpeedRatio;
}


void DummyRobot::SetJointAcceleration(float _acc)
{
    if (_acc < 0)_acc = 0;
    else if (_acc > 100) _acc = 100;

    for (int i = 1; i <= 6; i++)
        motorJ[i]->SetAcceleration(_acc / 100 * DEFAULT_JOINT_ACCELERATION_BASES.a[i - 1]);
}


void DummyRobot::CalibrateHomeOffset()
{
    if (commandMode == COMMAND_STREAM)
        return;

    // Disable FixUpdate, but not disable motors
    isEnabled = false;
    hand->OnArmEnable(true);
    motorJ[ALL]->SetEnable(true);

    // 1.Manually move joints to L-Pose [precisely]
    // ...
    motorJ[2]->SetCurrentLimit(0.5);
    motorJ[3]->SetCurrentLimit(0.5);
    osDelay(500);

    // 2.Apply Home-Offset the first time
    // 设零点必须逐个关节发：广播（节点 0）夹爪也会收到，它的零点会被改成手指当时的位置
    for (int j = 1; j <= 6; j++)
        motorJ[j]->ApplyPositionAsHome();
    osDelay(500);

    // 3.Go to Resting-Pose
    initPose = DOF6Kinematic::Joint6D_t(0, 0, 90, 0, 0, 0);
    currentJoints = DOF6Kinematic::Joint6D_t(0, 0, 90, 0, 0, 0);
    Resting();
    osDelay(500);

    // 4.Apply Home-Offset the second time
    for (int j = 1; j <= 6; j++)
        motorJ[j]->ApplyPositionAsHome();
    osDelay(500);
    motorJ[2]->SetCurrentLimit(1);
    motorJ[3]->SetCurrentLimit(1);
    osDelay(500);

    Reboot();
}


void DummyRobot::Homing()
{
    // 流式模式下 MoveJ 被拒，下面的 MoveJoints(targetJoints) 会发旧目标，必须先退出流式
    if (commandMode == COMMAND_STREAM)
        return;

    float lastSpeed = jointSpeed;
    SetJointSpeed(10);

    MoveJ(0, 0, 90, 0, 0, 0);
    MoveJoints(targetJoints);
    while (IsMoving())
        osDelay(10);

    SetJointSpeed(lastSpeed);
}


void DummyRobot::Resting()
{
    if (commandMode == COMMAND_STREAM)
        return;

    float lastSpeed = jointSpeed;
    SetJointSpeed(10);

    MoveJ(REST_POSE.a[0], REST_POSE.a[1], REST_POSE.a[2],
          REST_POSE.a[3], REST_POSE.a[4], REST_POSE.a[5]);
    MoveJoints(targetJoints);
    while (IsMoving())
        osDelay(10);

    SetJointSpeed(lastSpeed);
}


void DummyRobot::SetEnable(bool _enable)
{
    if (!_enable && commandMode == COMMAND_STREAM)
    {
        taskENTER_CRITICAL();
        streamCtrl.Abort();
        taskEXIT_CRITICAL();
        targetJoints = currentJoints;
        commandMode = DEFAULT_COMMAND_MODE;
        SetCommandMode(DEFAULT_COMMAND_MODE);
    }
    hand->OnArmEnable(_enable);     // 广播使能夹爪也会收到：先给它限流、关堵转保护
    motorJ[ALL]->SetEnable(_enable);
    isEnabled = _enable;
}

void DummyRobot::SetRGBEnable(bool _enable)
{
    isRGBEnabled = _enable;
}

bool DummyRobot::GetRGBEnabled()
{
    return isRGBEnabled;
}

void DummyRobot::SetRGBMode(uint32_t mode)
{
    rgbMode = mode;
}

uint32_t DummyRobot::GetRGBMode()
{
    return rgbMode;
}

void DummyRobot::UpdateJointPose6D()
{
    dof6Solver->SolveFK(currentJoints, currentPose6D);
    currentPose6D.X *= 1000; // m -> mm
    currentPose6D.Y *= 1000; // m -> mm
    currentPose6D.Z *= 1000; // m -> mm
}


bool DummyRobot::IsMoving()
{
    return jointsStateFlag != 0b1111110;
}


bool DummyRobot::IsEnabled()
{
    return isEnabled;
}


void DummyRobot::SetCommandMode(uint32_t _mode)
{
    if (_mode < COMMAND_TARGET_POINT_SEQUENTIAL ||
        _mode > COMMAND_MOTOR_TUNING)
        return;
    // 流式模式只能经 stream_end（或失能、急停）退出
    if (commandMode == COMMAND_STREAM && streamCtrl.GetState() != stream::STATE_IDLE)
        return;

    commandMode = static_cast<CommandMode>(_mode);

    switch (commandMode)
    {
        case COMMAND_TARGET_POINT_SEQUENTIAL:
        case COMMAND_TARGET_POINT_INTERRUPTABLE:
            jointSpeedRatio = 1;
            SetJointAcceleration(DEFAULT_JOINT_ACCELERATION_LOW);
            break;
        case COMMAND_CONTINUES_TRAJECTORY:
            SetJointAcceleration(DEFAULT_JOINT_ACCELERATION_HIGH);
            jointSpeedRatio = 0.3;
            break;
        case COMMAND_MOTOR_TUNING:
            break;
    }
}


/* 夹爪 V3 -------------------------------------------------------------------*/
// 原来的 DummyHand 是稚晖君原版夹爪板的协议（0x01 = 最大电流、0x02 = 角度），
// 发到 Motor-42 驱动板上分别是“使能”和“编码器校准”，所以整段重写。
// 发帧用局部缓冲：USB 线程（Fibre、文本指令）和控制线程都会调到这里，
// CanSendMessage 用一个计数为 1 的信号量把 HAL_CAN_AddTxMessage 串起来，数据当场拷进邮箱。

DummyHand::DummyHand(CAN_HandleTypeDef* _hcan, uint8_t _id) :
    nodeID(_id), hcan(_hcan)
{
}


void DummyHand::Send(const handv3::Frame &_frame)
{
    CAN_TxHeaderTypeDef header =
        {
            .StdId = handv3::StdId(nodeID, _frame.cmd),
            .ExtId = 0,
            .IDE = CAN_ID_STD,
            .RTR = CAN_RTR_DATA,
            .DLC = 8,
            .TransmitGlobalTime = DISABLE
        };
    uint8_t data[8];
    memcpy(data, _frame.data, sizeof(data));
    CanSendMessage(get_can_ctx(hcan), data, &header);
}


void DummyHand::Configure()
{
    handv3::Frame frames[handv3::kConfigFrames];
    int n = link.ConfigFrames(frames);
    for (int i = 0; i < n; i++)
        Send(frames[i]);
    configured = true;
}


bool DummyHand::SetOpening(float _mm)
{
    handv3::Frame frame;
    if (!link.MoveTo(_mm, &frame))
        return false;
    // 驱动板失能时收到位置指令会直接进位置模式，所以第一次动之前先把电流上限、堵转保护设好
    if (!configured)
        Configure();
    Send(frame);
    enabled = true;
    return true;
}


bool DummyHand::SetSpeed(float _mmPerS)
{
    return link.SetSpeed(_mmPerS);
}


void DummyHand::SetAngle(float _angle)
{
    SetOpening(handv3::Link::AngleToOpening(_angle));
}


void DummyHand::SetMaxCurrent(float _val)
{
    handv3::Frame frame;
    if (link.CurrentLimit(_val, &frame))
        Send(frame);
}


void DummyHand::SetEnable(bool _enable)
{
    if (_enable)
        Configure();    // 先限流、关堵转保护，再使能
    handv3::Frame frame;
    handv3::Link::Enable(_enable, &frame);
    Send(frame);
    enabled = _enable;
}


bool DummyHand::ApplyHome()
{
    // 零点要在手指卡着 33 mm 量块、电机没出力的时候设；使能状态下设，驱动板的位置目标会跟着跳
    if (enabled)
        return false;
    handv3::Frame frame;
    handv3::Link::ApplyHome(&frame);
    Send(frame);
    link.target = SG_OPEN_MID_MM;
    return true;
}


void DummyHand::OnArmEnable(bool _enable)
{
    // 在整臂广播使能之前调用：夹爪也会收到那一帧，先把它的电流上限和堵转保护设好
    if (_enable)
        Configure();
    enabled = _enable;
}


void DummyHand::Tick()
{
    handv3::Frame frame;
    if (link.Tick(&frame))
        Send(frame);
}


void DummyHand::OnCanReply(uint8_t _cmd, const uint8_t* _data)
{
    link.OnReply(_cmd, _data);
}


uint32_t DummyRobot::CommandHandler::Push(const std::string &_cmd)
{
    osStatus_t status = osMessageQueuePut(commandFifo, _cmd.c_str(), 0U, 0U);
    if (status == osOK)
        return osMessageQueueGetSpace(commandFifo);

    return 0xFF; // failed
}


void DummyRobot::CommandHandler::EmergencyStop()
{
    if (context->commandMode == COMMAND_STREAM)
    {
        taskENTER_CRITICAL();
        context->streamCtrl.Abort();
        taskEXIT_CRITICAL();
        context->commandMode = context->DEFAULT_COMMAND_MODE;
        context->SetCommandMode(context->DEFAULT_COMMAND_MODE);
    }
    context->MoveJ(context->currentJoints.a[0], context->currentJoints.a[1], context->currentJoints.a[2],
                   context->currentJoints.a[3], context->currentJoints.a[4], context->currentJoints.a[5]);
    context->MoveJoints(context->targetJoints);
    context->isEnabled = false;
    ClearFifo();
}


std::string DummyRobot::CommandHandler::Pop(uint32_t timeout)
{
    osStatus_t status = osMessageQueueGet(commandFifo, strBuffer, nullptr, timeout);

    return std::string{strBuffer};
}


uint32_t DummyRobot::CommandHandler::GetSpace()
{
    return osMessageQueueGetSpace(commandFifo);
}


uint32_t DummyRobot::CommandHandler::ParseCommand(const std::string &_cmd)
{
    uint8_t argNum;

    switch (context->commandMode)
    {
        case COMMAND_TARGET_POINT_SEQUENTIAL:
        case COMMAND_CONTINUES_TRAJECTORY:
            if (_cmd[0] == '>' || _cmd[0] == '&')
            {
                float joints[6];
                float speed;

                if (_cmd[0] == '>')
                    argNum = sscanf(_cmd.c_str(), ">%f,%f,%f,%f,%f,%f,%f", joints, joints + 1, joints + 2,
                                    joints + 3, joints + 4, joints + 5, &speed);
                if (_cmd[0] == '&')
                    argNum = sscanf(_cmd.c_str(), "&%f,%f,%f,%f,%f,%f,%f", joints, joints + 1, joints + 2,
                                    joints + 3, joints + 4, joints + 5, &speed);
                if (argNum == 6)
                {
                    context->MoveJ(joints[0], joints[1], joints[2],
                                   joints[3], joints[4], joints[5]);
                } else if (argNum == 7)
                {
                    context->SetJointSpeed(speed);
                    context->MoveJ(joints[0], joints[1], joints[2],
                                   joints[3], joints[4], joints[5]);
                }
                // Trigger a transmission immediately, in case IsMoving() returns false
                context->MoveJoints(context->targetJoints);

                while (context->IsMoving() && context->IsEnabled())
                    osDelay(5);
                Respond(*usbStreamOutputPtr, "ok");
                Respond(*uart4StreamOutputPtr, "ok");
            } else if (_cmd[0] == '@')
            {
                float pose[6];
                float speed;

                argNum = sscanf(_cmd.c_str(), "@%f,%f,%f,%f,%f,%f,%f", pose, pose + 1, pose + 2,
                                pose + 3, pose + 4, pose + 5, &speed);
                if (argNum == 6)
                {
                    context->MoveL(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
                } else if (argNum == 7)
                {
                    context->SetJointSpeed(speed);
                    context->MoveL(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
                }
                Respond(*usbStreamOutputPtr, "ok");
                Respond(*uart4StreamOutputPtr, "ok");
            }

            break;

        case COMMAND_TARGET_POINT_INTERRUPTABLE:
            if (_cmd[0] == '>' || _cmd[0] == '&')
            {
                float joints[6];
                float speed;

                if (_cmd[0] == '>')
                    argNum = sscanf(_cmd.c_str(), ">%f,%f,%f,%f,%f,%f,%f", joints, joints + 1, joints + 2,
                                    joints + 3, joints + 4, joints + 5, &speed);
                if (_cmd[0] == '&')
                    argNum = sscanf(_cmd.c_str(), "&%f,%f,%f,%f,%f,%f,%f", joints, joints + 1, joints + 2,
                                    joints + 3, joints + 4, joints + 5, &speed);
                if (argNum == 6)
                {
                    context->MoveJ(joints[0], joints[1], joints[2],
                                   joints[3], joints[4], joints[5]);
                } else if (argNum == 7)
                {
                    context->SetJointSpeed(speed);
                    context->MoveJ(joints[0], joints[1], joints[2],
                                   joints[3], joints[4], joints[5]);
                }
                Respond(*usbStreamOutputPtr, "ok");
                Respond(*uart4StreamOutputPtr, "ok");
            } else if (_cmd[0] == '@')
            {
                float pose[6];
                float speed;

                argNum = sscanf(_cmd.c_str(), "@%f,%f,%f,%f,%f,%f,%f", pose, pose + 1, pose + 2,
                                pose + 3, pose + 4, pose + 5, &speed);
                if (argNum == 6)
                {
                    context->MoveL(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
                } else if (argNum == 7)
                {
                    context->SetJointSpeed(speed);
                    context->MoveL(pose[0], pose[1], pose[2], pose[3], pose[4], pose[5]);
                }
                Respond(*usbStreamOutputPtr, "ok");
                Respond(*uart4StreamOutputPtr, "ok");
            }
            break;

        case COMMAND_MOTOR_TUNING:
            break;
    }

    return osMessageQueueGetSpace(commandFifo);
}


void DummyRobot::CommandHandler::ClearFifo()
{
    osMessageQueueReset(commandFifo);
}


void DummyRobot::TuningHelper::SetTuningFlag(uint8_t _flag)
{
    tuningFlag = _flag;
}


void DummyRobot::TuningHelper::Tick(uint32_t _timeMillis)
{
    time += PI * 2 * frequency * (float) _timeMillis / 1000.0f;
    float delta = amplitude * sinf(time);

    for (int i = 1; i <= 6; i++)
        if (tuningFlag & (1 << (i - 1)))
            context->motorJ[i]->SetAngle(delta);
}


void DummyRobot::TuningHelper::SetFreqAndAmp(float _freq, float _amp)
{
    if (_freq > 5)_freq = 5;
    else if (_freq < 0.1) _freq = 0.1;
    if (_amp > 50)_amp = 50;
    else if (_amp < 1) _amp = 1;

    frequency = _freq;
    amplitude = _amp;
}


/* 流式伺服 ------------------------------------------------------------------*/

bool DummyRobot::StreamBegin(uint32_t _timeoutMs, float _maxVel, float _maxAcc)
{
    if (!isEnabled)
        return false;
    if (_timeoutMs < 20 || _timeoutMs > 500)
        return false;
    if (!(_maxVel > 0 && _maxVel <= 60) || !(_maxAcc > 0 && _maxAcc <= 300))
        return false;
    // 追赶余量不能为 0：参考停下后电机限速 = 余量，为 0 时电机追不上最后一点滞后
    if (!(streamLeadS >= 0 && streamLeadS <= 0.1f) || !(streamCatchUp >= 1 && streamCatchUp <= 20))
        return false;

    if (commandMode == COMMAND_STREAM)
    {
        // 故障锁存后可以原地重新开始；正常运行中不能重复开始
        if (streamCtrl.GetState() != stream::STATE_HALTED)
            return false;
    } else
    {
        if (commandMode != COMMAND_TARGET_POINT_INTERRUPTABLE &&
            commandMode != COMMAND_TARGET_POINT_SEQUENTIAL)
            return false;
        if (IsMoving())
            return false;
    }

    stream::Config config;
    config.timeoutUs = _timeoutMs * 1000;
    config.maxVel = _maxVel;
    config.maxAcc = _maxAcc;
    config.leadS = streamLeadS;
    config.catchUp = streamCatchUp;

    float measured[stream::kJoints];
    for (int j = 0; j < stream::kJoints; j++)
        measured[j] = currentJoints.a[j];

    taskENTER_CRITICAL();
    bool ok = streamCtrl.Begin(measured, StreamClockUs(), config);
    taskEXIT_CRITICAL();
    if (!ok)
        return false;

    if (commandMode != COMMAND_STREAM)
    {
        // 电机自己的加速度放到最大，真正的加速度限制由主控参考负责
        SetJointAcceleration(DEFAULT_JOINT_ACCELERATION_HIGH);
        commandMode = COMMAND_STREAM;
    }
    return true;
}


void DummyRobot::StreamEnd()
{
    taskENTER_CRITICAL();
    streamCtrl.RequestStop();
    taskEXIT_CRITICAL();
}


void DummyRobot::StreamTick()
{
    float measured[stream::kJoints];
    uint32_t ages[stream::kJoints];
    float target[stream::kJoints];
    float velCap[stream::kJoints];
    float reference[stream::kJoints];

    // 取时刻、回包年龄、Tick 放在同一个临界区：CAN 中断（优先级 5）和 USB 线程的 Submit 都被挡在外面，
    // 不会出现“回包 / 指令时刻比 now 还晚”，否则差值回绕会误报电机掉线或看门狗
    taskENTER_CRITICAL();
    uint32_t now = StreamClockUs();
    for (int j = 0; j < stream::kJoints; j++)
    {
        measured[j] = currentJoints.a[j];
        ages[j] = now - motorJ[j + 1]->lastReplyUs;
    }
    bool active = streamCtrl.Tick(now, measured, ages, target, velCap);
    for (int j = 0; j < stream::kJoints; j++)
        reference[j] = streamCtrl.Reference()[j];
    const stream::Stats &stats = streamCtrl.GetStats();
    streamFault = streamCtrl.GetFault();
    streamAccepted = stats.accepted;
    streamRejected = stats.rejected;
    streamWatchdog = stats.watchdog;
    streamClamped = stats.clamped;
    taskEXIT_CRITICAL();
    streamTickUs = now;

    for (int j = 0; j < stream::kJoints; j++)
        targetJoints.a[j] = reference[j];

    if (active)
    {
        for (int j = 1; j <= 6; j++)
        {
            float motorVel = velCap[j - 1] * (float) motorJ[j]->reduction / 360.0f;   // °/s → 电机 r/s
            dynamicJointSpeeds.a[j - 1] = motorVel;
            motorJ[j]->SetAngleWithVelocityLimit(target[j - 1] - initPose.a[j - 1], motorVel);
        }
    } else
    {
        // 已减速到停并回到 IDLE：交还给可中断点位模式，保持在最后的参考位置
        commandMode = DEFAULT_COMMAND_MODE;
        SetCommandMode(DEFAULT_COMMAND_MODE);
        MoveJoints(targetJoints);
    }
}


size_t DummyRobot::StreamExchange(const uint8_t* _in, size_t _inLen, uint8_t* _out, size_t _outCap)
{
    stream::Command command;
    if (stream::ParseCommand(_in, _inLen, &command))
    {
        taskENTER_CRITICAL();
        streamCtrl.Submit(command, StreamClockUs());
        taskEXIT_CRITICAL();
    }
    return StreamState(nullptr, 0, _out, _outCap);
}


size_t DummyRobot::StreamState(const uint8_t* _in, size_t _inLen, uint8_t* _out, size_t _outCap)
{
    (void) _in;
    (void) _inLen;

    stream::StateSnapshot snapshot{};
    uint32_t maxAge = 0;

    // 时间戳与关节角同一时刻取（挡住 CAN 中断，6 个角不会一半新一半旧）
    taskENTER_CRITICAL();
    uint32_t now = StreamClockUs();
    snapshot.timestampUs = now;
    for (int j = 0; j < stream::kJoints; j++)
    {
        snapshot.measured[j] = currentJoints.a[j];
        uint32_t age = now - motorJ[j + 1]->lastReplyUs;
        if (age > maxAge)
            maxAge = age;
    }
    snapshot.maxReplyAgeUs = maxAge;
    snapshot.seq = streamCtrl.LastSeq();
    uint16_t flags = streamCtrl.Flags();
    snapshot.trackingError = streamCtrl.TrackingError();
    snapshot.state = streamCtrl.GetState();
    snapshot.fault = streamCtrl.GetFault();
    taskEXIT_CRITICAL();

    if (isEnabled)
        flags |= stream::FLAG_ENABLED;
    for (int j = 1; j <= 6; j++)
        if (jointsStateFlag & (1 << j))
            flags |= (uint16_t) (1u << (stream::kFinishedShift + j - 1));
    snapshot.flags = flags;

    return stream::PackState(snapshot, _out, _outCap);
}
