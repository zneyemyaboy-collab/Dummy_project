// 夹爪 V3（42 步进 + Motor-42 闭环驱动板，7 号节点）的纯逻辑部分。
// 不依赖 HAL / FreeRTOS，电脑端可以直接编译测试（host_tests/test_hand_v3.cpp）。
// 组帧用 actuators/stepper_gripper/stepper_gripper_protocol.h，
// 它和 gripper_v3_design/firmware/ 里那份逐字节相同（那边有和 Python 编解码的逐字节比对）。
//
// 驱动板行为（dummy-42motor-fw/UserApp/protocols/interface_can.cpp）：
//   0x01 使能后进速度模式、速度给定 0，原地保持，不会自己跑到某个位置；
//   0x07 位置 + 限速（圈、圈/秒），失能状态下收到也会直接进位置模式（相当于使能），每次都回一帧 0x23；
//   0x12 / 0x14 / 0x1B 第 5 字节为 0 时只改内存不写 EEPROM；0x15 设零点一定写 EEPROM；
//   0x21 回电流给定值（A），0x23 回位置（圈），第 5 字节都是“走完”标志；
//   只处理节点号为 0（广播）或自己的帧，所以发给 7 号的帧关节不会理会。
#ifndef REF_STM32F4_FW_HAND_V3_LINK_H
#define REF_STM32F4_FW_HAND_V3_LINK_H

#include <stdint.h>
#include <string.h>
#include "actuators/stepper_gripper/stepper_gripper_protocol.h"

// 张开时电机位置的符号，装机后看实际转向定；用 CMake 的 -DHAND_V3_DIRECTION=-1 改
#ifndef HAND_V3_DIRECTION
#define HAND_V3_DIRECTION 1
#endif

namespace handv3
{
    constexpr uint8_t kJointNodeMax = 6;        // motorJ[] 只有 0（广播）～6
    constexpr float kMaxCurrentDefault = 0.8f;  // A，电流上限 = 夹持力上限（1 A 约 8 N）
    constexpr float kSpeedDefault = 80.0f;      // mm/s，开口变化速度
    constexpr float kSpeedMin = 5.0f;
    constexpr float kSpeedMax = 300.0f;
    constexpr float kAcceleration = 20.0f;      // 电机 圈/秒²（驱动板出厂是 100）
    constexpr float kLegacyAngleMax = 30.0f;    // 旧接口 set_angle 的满量程
    constexpr uint32_t kTickMs = 5;             // 控制线程 200 Hz
    constexpr uint32_t kPollPeriod = 4;         // 每 4 拍问一次位置、一次电流（各 50 Hz）
    constexpr uint32_t kAgeMaxMs = 60000;       // 回包年龄封顶，也是“从没收到过”的初值
    constexpr int kConfigFrames = 3;


    // CAN1 回包该交给谁。关节数组只有 0～6 号，别的节点（包括夹爪）绝不能拿来当下标。
    enum Route
    {
        ROUTE_JOINT,
        ROUTE_HAND,
        ROUTE_DROP
    };

    inline Route RouteReply(uint8_t _id, uint8_t _handId)
    {
        if (_id == _handId)
            return ROUTE_HAND;
        if (_id <= kJointNodeMax)
            return ROUTE_JOINT;
        return ROUTE_DROP;
    }


    inline uint16_t StdId(uint8_t _node, uint8_t _cmd)
    {
        return (uint16_t) ((_node << 7) | (_cmd & 0x7Fu));
    }

    // 固件用 -Ofast 编译（含 -ffinite-math-only），isfinite / NaN 比较可能被优化掉，所以直接看位
    inline bool IsFinite(float _v)
    {
        uint32_t bits;
        memcpy(&bits, &_v, sizeof(bits));
        return (bits & 0x7F800000u) != 0x7F800000u;
    }


    struct Frame
    {
        uint8_t cmd;
        uint8_t data[8];
    };


    class Link
    {
    public:
        float maxCurrent = kMaxCurrentDefault;  // A
        float speed = kSpeedDefault;            // mm/s，下一条位置指令起生效
        float direction = (float) (HAND_V3_DIRECTION);
        float target = SG_OPEN_MID_MM;          // mm，最近一次给定

        // 以下由回包更新（CAN 中断里写，都是 32 位，单次读写是原子的）
        volatile float opening = SG_OPEN_MID_MM;    // mm
        volatile float current = 0;                 // A，驱动板的电流给定值，带符号
        volatile uint32_t finished = 0;             // 1 = 位置规划走完；夹住东西时是 0
        volatile uint32_t replyAgeMs = kAgeMaxMs;   // 距离上一帧回包多久；一直是 60000 说明夹爪不在线


        // 旧接口 set_angle / !OPEN / !CLOSE：0～30 按比例对应开口 0～66 mm
        static float AngleToOpening(float _angle)
        {
            if (!IsFinite(_angle)) return -1.0f;    // 交给 MoveTo 拒掉
            if (_angle > kLegacyAngleMax) _angle = kLegacyAngleMax;
            if (_angle < 0) _angle = 0;
            return _angle / kLegacyAngleMax * SG_OPEN_MAX_MM;
        }

        bool SetSpeed(float _mmPerS)
        {
            if (!IsFinite(_mmPerS))
                return false;
            if (_mmPerS < kSpeedMin) _mmPerS = kSpeedMin;
            if (_mmPerS > kSpeedMax) _mmPerS = kSpeedMax;
            speed = _mmPerS;
            return true;
        }

        // 位置指令用的限速（电机 圈/秒）
        float SpeedTurns() const
        {
            return speed / SG_MM_PER_TURN;
        }

        // 开口给定。数值不是有限数或为负时不发（返回 false）：
        // 驱动板会把 NaN 当成 0 圈，夹爪会自己跑到 33 mm
        bool MoveTo(float _mm, Frame* _out)
        {
            if (!IsFinite(_mm) || _mm < SG_OPEN_MIN_MM)
                return false;
            if (_mm > SG_OPEN_MAX_MM) _mm = SG_OPEN_MAX_MM;
            target = _mm;
            sg_pack_position_vel(sg_opening_to_turns(_mm, direction), SpeedTurns(), _out->data);
            _out->cmd = SG_CMD_POSITION_VEL_LIMIT;
            return true;
        }

        // 电流上限，0～1.8 A，不写 EEPROM
        bool CurrentLimit(float _amp, Frame* _out)
        {
            if (!IsFinite(_amp))
                return false;
            if (_amp < 0) _amp = 0;
            if (_amp > SG_CURRENT_LIMIT_MAX) _amp = SG_CURRENT_LIMIT_MAX;
            maxCurrent = _amp;
            sg_pack_current_limit(_amp, 0, _out->data);
            _out->cmd = SG_CMD_SET_CURRENT_LIMIT;
            return true;
        }

        // 使能前 / 第一次动作前要发的三帧：电流上限、加速度、关堵转保护（都不写 EEPROM）。
        // 堵转保护必须关：开着的话夹住 1 秒后驱动板会自己断电松手。
        int ConfigFrames(Frame _out[kConfigFrames])
        {
            CurrentLimit(maxCurrent, &_out[0]);
            sg_pack_float_flag(kAcceleration, 0, _out[1].data);
            _out[1].cmd = SG_CMD_SET_ACCELERATION;
            sg_pack_u32_flag(0, 0, _out[2].data);
            _out[2].cmd = SG_CMD_SET_STALL_PROTECT;
            return kConfigFrames;
        }

        static void Enable(bool _enable, Frame* _out)
        {
            sg_pack_enable(_enable ? 1 : 0, _out->data);
            _out->cmd = SG_CMD_ENABLE;
        }

        // 把当前位置存成零点（驱动板写 EEPROM）。只在装机时用：夹爪失能，手指卡在开口 33 mm 的量块上再发
        static void ApplyHome(Frame* _out)
        {
            sg_pack_query(_out->data);
            _out->cmd = SG_CMD_SET_HOME;
        }

        // 控制线程每拍调一次。返回 true 时 _out 是这一拍要发的查询帧。
        // 整臂使能后主控不再广播 0x23，夹爪的位置和电流都得自己问。
        bool Tick(Frame* _out)
        {
            uint32_t age = replyAgeMs;
            if (age < kAgeMaxMs)
                replyAgeMs = (age + kTickMs > kAgeMaxMs) ? kAgeMaxMs : age + kTickMs;

            uint32_t phase = tick++ % kPollPeriod;
            if (phase == 0)
                _out->cmd = SG_CMD_GET_POSITION;
            else if (phase == kPollPeriod / 2)
                _out->cmd = SG_CMD_GET_CURRENT;
            else
                return false;
            sg_pack_query(_out->data);
            return true;
        }

        // 回包（7 号节点发来的帧），在 CAN 中断里调用
        void OnReply(uint8_t _cmd, const uint8_t* _data)
        {
            if (_cmd != SG_CMD_GET_POSITION && _cmd != SG_CMD_GET_CURRENT)
                return;
            float value = sg_unpack_float(_data);
            if (!IsFinite(value))
                return;

            if (_cmd == SG_CMD_GET_POSITION)
                opening = sg_turns_to_opening(value, direction);
            else
                current = value;
            finished = sg_unpack_finished(_data) ? 1 : 0;
            replyAgeMs = 0;
        }


    private:
        uint32_t tick = 0;
    };
}

#endif //REF_STM32F4_FW_HAND_V3_LINK_H
