/* Dummy V2 夹爪：42 步进 + Motor-42 闭环驱动板的 CAN 协议（可移植 C 头文件，主控和上位机都能用）。
 *
 * 帧 ID = (节点号 << 7) | 命令码，11 位标准帧，1 Mbps，夹爪用 7 号节点。
 * 位置单位：电机轴圈数，零点 = 开口正中（33 mm），全行程 ±0.328 圈。
 * 与 firmware/stepper_gripper_codec.py 逐字节一致（test_protocol.py 会比对）。
 *
 * 不要发 0x02（编码器校准）；不要打开堵转保护（0x1B）。
 */
#ifndef STEPPER_GRIPPER_PROTOCOL_H
#define STEPPER_GRIPPER_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#define SG_NODE_ID 7u
#define SG_CAN_ID(cmd) ((uint16_t)((SG_NODE_ID << 7) | ((cmd) & 0x7Fu)))

#define SG_CMD_ENABLE             0x01u
#define SG_CMD_CURRENT            0x03u
#define SG_CMD_POSITION           0x05u
#define SG_CMD_POSITION_VEL_LIMIT 0x07u
#define SG_CMD_SET_CURRENT_LIMIT  0x12u
#define SG_CMD_SET_VELOCITY_LIMIT 0x13u
#define SG_CMD_SET_ACCELERATION   0x14u
#define SG_CMD_SET_HOME           0x15u
#define SG_CMD_SET_STALL_PROTECT  0x1Bu
#define SG_CMD_GET_CURRENT        0x21u
#define SG_CMD_GET_VELOCITY       0x22u
#define SG_CMD_GET_POSITION       0x23u
#define SG_CMD_GET_TEMPERATURE    0x25u

#define SG_PITCH_R_MM        8.0f
#define SG_OPEN_MIN_MM       0.0f
#define SG_OPEN_MAX_MM       66.0f
#define SG_OPEN_MID_MM       33.0f
#define SG_MM_PER_TURN       (4.0f * 3.14159265358979323846f * SG_PITCH_R_MM)
#define SG_KT_NM_PER_A       0.1523f   /* 0.28 N·m / (√2 × 1.3 A)，手册值，装机后标定 */
#define SG_CURRENT_LIMIT_MAX 1.8f      /* A */

static inline void sg_pack_u32_flag(uint32_t v, uint8_t flag, uint8_t out[8])
{
    memset(out, 0, 8);
    memcpy(out, &v, sizeof(v));
    out[4] = flag ? 1u : 0u;
}

static inline void sg_pack_float_flag(float v, uint8_t flag, uint8_t out[8])
{
    memset(out, 0, 8);
    memcpy(out, &v, sizeof(v));
    out[4] = flag ? 1u : 0u;
}

/* 使能 / 失能 → SG_CMD_ENABLE */
static inline void sg_pack_enable(uint8_t enabled, uint8_t out[8])
{
    sg_pack_u32_flag(enabled ? 1u : 0u, 0, out);
}

/* 位置给定（圈）→ SG_CMD_POSITION；ack = 1 时驱动板立刻回一帧 0x23 */
static inline void sg_pack_position(float turns, uint8_t ack, uint8_t out[8])
{
    sg_pack_float_flag(turns, ack, out);
}

/* 位置 + 速度上限（圈/秒）→ SG_CMD_POSITION_VEL_LIMIT */
static inline void sg_pack_position_vel(float turns, float velocity_turns_s, uint8_t out[8])
{
    memcpy(out, &turns, sizeof(turns));
    memcpy(out + 4, &velocity_turns_s, sizeof(velocity_turns_s));
}

/* 电流上限（A）= 夹持力上限 → SG_CMD_SET_CURRENT_LIMIT；store = 0 不写 EEPROM */
static inline void sg_pack_current_limit(float current_a, uint8_t store, uint8_t out[8])
{
    if (current_a < 0.0f) current_a = 0.0f;
    if (current_a > SG_CURRENT_LIMIT_MAX) current_a = SG_CURRENT_LIMIT_MAX;
    sg_pack_float_flag(current_a, store, out);
}

/* 查询帧（0x21 / 0x22 / 0x23 / 0x25）数据全 0 */
static inline void sg_pack_query(uint8_t out[8])
{
    memset(out, 0, 8);
}

static inline float sg_unpack_float(const uint8_t data[8])
{
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}

static inline uint8_t sg_unpack_finished(const uint8_t data[8])
{
    return data[4] != 0;
}

/* 开口（mm）↔ 电机位置（圈）；direction 取 +1 或 -1，装机后按实际转向定 */
static inline float sg_opening_to_turns(float opening_mm, float direction)
{
    if (opening_mm < SG_OPEN_MIN_MM) opening_mm = SG_OPEN_MIN_MM;
    if (opening_mm > SG_OPEN_MAX_MM) opening_mm = SG_OPEN_MAX_MM;
    return direction * (opening_mm - SG_OPEN_MID_MM) / SG_MM_PER_TURN;
}

static inline float sg_turns_to_opening(float turns, float direction)
{
    return SG_OPEN_MID_MM + direction * turns * SG_MM_PER_TURN;
}

/* 电流（A）→ 单侧夹持力估计（N）；efficiency 建议先取 0.85 */
static inline float sg_current_to_force(float current_a, float efficiency)
{
    if (current_a < 0.0f) current_a = -current_a;
    return current_a * SG_KT_NM_PER_A * efficiency / (2.0f * SG_PITCH_R_MM * 1e-3f);
}

#endif /* STEPPER_GRIPPER_PROTOCOL_H */
