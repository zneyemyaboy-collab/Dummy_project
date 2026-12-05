#ifndef REF_STM32F4_FW_DUMMY_ROBOT_H
#define REF_STM32F4_FW_DUMMY_ROBOT_H

#include "algorithms/kinematic/6dof_kinematic.h"
#include "actuators/ctrl_step/ctrl_step.hpp"
#include "instances/stream_controller.h"
#include "instances/stream_endpoint.hpp"
#include "instances/hand_v3_link.h"
#include "string"
#define ALL 0

/*
  |   PARAMS   | `current_limit` | `acceleration` | `dce_kp` | `dce_kv` | `dce_ki` | `dce_kd` |
  | ---------- | --------------- | -------------- | -------- | -------- | -------- | -------- |
  | **Joint1** | 2               | 30             | 1000     | 80       | 200      | 250      |
  | **Joint2** | 2               | 30             | 1000     | 80       | 200      | 200      |
  | **Joint3** | 2               | 30             | 1500     | 80       | 200      | 250      |
  | **Joint4** | 2               | 30             | 1000     | 80       | 200      | 250      |
  | **Joint5** | 2               | 30             | 1000     | 80       | 200      | 250      |
  | **Joint6** | 2               | 30             | 1000     | 80       | 200      | 250      |
 */


// 夹爪 V3：42 步进 + Motor-42 闭环驱动板（和 J1～J3 同一块板、同一份固件），7 号节点。
// 协议、换算和轮询都在 hand_v3_link.h（电脑端有单元测试），这里只管发帧。
// 设计资料：gripper_v3_design/（README.md、firmware/MAIN_CONTROLLER_CHANGES.md）。
class DummyHand
{
public:
    uint8_t nodeID = 7;
    handv3::Link link;


    DummyHand(CAN_HandleTypeDef* _hcan, uint8_t _id);


    // Fibre 接口：名字、参数类型、顺序都不能改。K230 按协议描述的长度和 CRC 认固件，
    // 这里一变，所有端点号和 CRC 都跟着变，K230 就连不上了（见 docs/FIRMWARE_STREAMING_SERVO_DESIGN.md §3.1）。
    void SetAngle(float _angle);        // 兼容旧接口：0～30 按比例对应开口 0～66 mm
    void SetMaxCurrent(float _val);     // 电流上限 0～1.8 A = 夹持力上限，不写 EEPROM
    void SetEnable(bool _enable);

    // 以下只在固件内部和 USB 文本指令（#HAND_…）里用，不进 Fibre 协议描述
    bool SetOpening(float _mm);         // 0～66 mm；夹东西时给比物体小的开口，电流顶到上限就是夹住
    bool SetSpeed(float _mmPerS);       // 5～300 mm/s，下一条开口指令起生效
    bool ApplyHome();                   // 当前位置存成零点（33 mm），夹爪失能时才允许
    void OnArmEnable(bool _enable);     // 整臂广播使能 / 失能之后调用（夹爪也收到了那一帧）
    void Tick();                        // 控制线程每拍调用：轮询位置和电流
    void OnCanReply(uint8_t _cmd, const uint8_t* _data);
    bool IsEnabled() const { return enabled; }


    // Communication protocol definitions
    auto MakeProtocolDefinitions()
    {
        return make_protocol_member_list(
            make_protocol_function("set_angle", *this, &DummyHand::SetAngle, "angle"),
            make_protocol_function("set_enable", *this, &DummyHand::SetEnable, "enable"),
            make_protocol_function("set_current_limit", *this, &DummyHand::SetMaxCurrent, "current")
        );
    }


private:
    CAN_HandleTypeDef* hcan;
    volatile bool enabled = false;
    volatile bool configured = false;   // 这次上电后发过配置帧没有

    void Send(const handv3::Frame &_frame);
    void Configure();
};


class DummyRobot
{
public:
    explicit DummyRobot(CAN_HandleTypeDef* _hcan);
    ~DummyRobot();


    enum CommandMode
    {
        COMMAND_TARGET_POINT_SEQUENTIAL = 1,
        COMMAND_TARGET_POINT_INTERRUPTABLE,
        COMMAND_CONTINUES_TRAJECTORY,
        COMMAND_MOTOR_TUNING,
        COMMAND_STREAM          // 只能经 stream_begin 进入，set_command_mode 不接受
    };


    class TuningHelper
    {
    public:
        explicit TuningHelper(DummyRobot* _context) : context(_context)
        {
        }

        void SetTuningFlag(uint8_t _flag);
        void Tick(uint32_t _timeMillis);
        void SetFreqAndAmp(float _freq, float _amp);


        // Communication protocol definitions
        auto MakeProtocolDefinitions()
        {
            return make_protocol_member_list(
                make_protocol_function("set_tuning_freq_amp", *this,
                                       &TuningHelper::SetFreqAndAmp, "freq", "amp"),
                make_protocol_function("set_tuning_flag", *this,
                                       &TuningHelper::SetTuningFlag, "flag")
            );
        }


    private:
        DummyRobot* context;
        float time = 0;
        uint8_t tuningFlag = 0;
        float frequency = 1;
        float amplitude = 1;
    };
    TuningHelper tuningHelper = TuningHelper(this);


    // This is the pose when power on.
    const DOF6Kinematic::Joint6D_t REST_POSE = {0, -75, 180, 0, 0, 0};
    const float DEFAULT_JOINT_SPEED = 80;  // degree/s
    const DOF6Kinematic::Joint6D_t DEFAULT_JOINT_ACCELERATION_BASES = {150, 100, 200, 200, 200, 200};
    const float DEFAULT_JOINT_ACCELERATION_LOW = 5;    // 0~100
    const float DEFAULT_JOINT_ACCELERATION_HIGH = 100;  // 0~100
    const CommandMode DEFAULT_COMMAND_MODE = COMMAND_TARGET_POINT_INTERRUPTABLE;


    DOF6Kinematic::Joint6D_t currentJoints = REST_POSE;
    DOF6Kinematic::Joint6D_t targetJoints = REST_POSE;
    DOF6Kinematic::Joint6D_t initPose = REST_POSE;
    DOF6Kinematic::Pose6D_t currentPose6D = {};
    volatile uint8_t jointsStateFlag = 0b00000000;
    CommandMode commandMode = DEFAULT_COMMAND_MODE;
    CtrlStepMotor* motorJ[7] = {nullptr};
    DummyHand* hand = {nullptr};


    void Init();
    bool MoveJ(float _j1, float _j2, float _j3, float _j4, float _j5, float _j6);
    bool MoveL(float _x, float _y, float _z, float _a, float _b, float _c);
    void MoveJoints(DOF6Kinematic::Joint6D_t _joints);
    void SetJointSpeed(float _speed);
    void SetJointAcceleration(float _acc);
    void UpdateJointAngles();
    void UpdateJointAnglesCallback();
    void UpdateJointPose6D();
    void Reboot();
    void SetEnable(bool _enable);
    void SetRGBEnable(bool _enable);
    bool GetRGBEnabled();
    void SetRGBMode(uint32_t mode);
    uint32_t GetRGBMode();
    void CalibrateHomeOffset();
    void Homing();
    void Resting();
    bool IsMoving();
    bool IsEnabled();
    void SetCommandMode(uint32_t _mode);

    // 流式伺服（见 docs/FIRMWARE_STREAMING_SERVO_DESIGN.md）
    bool StreamBegin(uint32_t _timeoutMs, float _maxVel, float _maxAcc);
    void StreamEnd();
    void StreamTick();
    size_t StreamExchange(const uint8_t* _in, size_t _inLen, uint8_t* _out, size_t _outCap);
    size_t StreamState(const uint8_t* _in, size_t _inLen, uint8_t* _out, size_t _outCap);


    // Communication protocol definitions
    auto MakeProtocolDefinitions()
    {
        return make_protocol_member_list(
            make_protocol_function("calibrate_home_offset", *this, &DummyRobot::CalibrateHomeOffset),
            make_protocol_function("homing", *this, &DummyRobot::Homing),
            make_protocol_function("resting", *this, &DummyRobot::Resting),
            make_protocol_object("joint_1", motorJ[1]->MakeProtocolDefinitions()),
            make_protocol_object("joint_2", motorJ[2]->MakeProtocolDefinitions()),
            make_protocol_object("joint_3", motorJ[3]->MakeProtocolDefinitions()),
            make_protocol_object("joint_4", motorJ[4]->MakeProtocolDefinitions()),
            make_protocol_object("joint_5", motorJ[5]->MakeProtocolDefinitions()),
            make_protocol_object("joint_6", motorJ[6]->MakeProtocolDefinitions()),
            make_protocol_object("joint_all", motorJ[ALL]->MakeProtocolDefinitions()),
            make_protocol_object("hand", hand->MakeProtocolDefinitions()),
            make_protocol_function("reboot", *this, &DummyRobot::Reboot),
            make_protocol_function("set_enable", *this, &DummyRobot::SetEnable, "enable"),
            make_protocol_function("set_rgb_enable", *this, &DummyRobot::SetRGBEnable, "enable"),
            make_protocol_function("set_rgb_mode", *this, &DummyRobot::SetRGBMode, "mode"),
            make_protocol_function("move_j", *this, &DummyRobot::MoveJ, "j1", "j2", "j3", "j4", "j5", "j6"),
            make_protocol_function("move_l", *this, &DummyRobot::MoveL, "x", "y", "z", "a", "b", "c"),
            make_protocol_function("set_joint_speed", *this, &DummyRobot::SetJointSpeed, "speed"),
            make_protocol_function("set_joint_acc", *this, &DummyRobot::SetJointAcceleration, "acc"),
            make_protocol_function("set_command_mode", *this, &DummyRobot::SetCommandMode, "mode"),
            make_protocol_object("tuning", tuningHelper.MakeProtocolDefinitions()),
            // 以下为流式伺服，必须追加在末尾：原有 0～335 号端点不变
            make_protocol_function("stream_begin", *this, &DummyRobot::StreamBegin,
                                   "timeout_ms", "max_vel", "max_acc"),
            make_protocol_function("stream_end", *this, &DummyRobot::StreamEnd),
            make_raw_endpoint("stream_exchange", *this, &DummyRobot::StreamExchange),
            make_raw_endpoint("stream_state", *this, &DummyRobot::StreamState),
            make_protocol_property("stream_lead_s", &streamLeadS),
            make_protocol_property("stream_catch_up", &streamCatchUp),
            make_protocol_ro_property("stream_fault", &streamFault),
            make_protocol_ro_property("stream_accepted", &streamAccepted),
            make_protocol_ro_property("stream_rejected", &streamRejected),
            make_protocol_ro_property("stream_watchdog", &streamWatchdog),
            make_protocol_ro_property("stream_clamped", &streamClamped)
        );
    }


    class CommandHandler
    {
    public:
        explicit CommandHandler(DummyRobot* _context) : context(_context)
        {
            commandFifo = osMessageQueueNew(16, 64, nullptr);
        }

        uint32_t Push(const std::string &_cmd);
        std::string Pop(uint32_t timeout);
        uint32_t ParseCommand(const std::string &_cmd);
        uint32_t GetSpace();
        void ClearFifo();
        void EmergencyStop();


    private:
        DummyRobot* context;
        osMessageQueueId_t commandFifo;
        char strBuffer[64]{};
    };
    CommandHandler commandHandler = CommandHandler(this);


private:
    CAN_HandleTypeDef* hcan;
    float jointSpeed = DEFAULT_JOINT_SPEED;
    float jointSpeedRatio = 1;
    DOF6Kinematic::Joint6D_t dynamicJointSpeeds = {0.5, 0.5, 0.5, 1.5, 1.5, 1.5};
    DOF6Kinematic* dof6Solver;
    bool isEnabled = false;
    bool isRGBEnabled = true;
    uint32_t rgbMode = 0;

    stream::Controller streamCtrl;
    float streamLeadS = 0;        // 给电机的目标超前量，0～0.1 s
    float streamCatchUp = 5;      // 电机限速余量，1～20 °/s
    uint32_t streamFault = 0;
    uint32_t streamAccepted = 0;
    uint32_t streamRejected = 0;
    uint32_t streamWatchdog = 0;
    uint32_t streamClamped = 0;
    uint32_t streamTickUs = 0;
};


#endif //REF_STM32F4_FW_DUMMY_ROBOT_H
