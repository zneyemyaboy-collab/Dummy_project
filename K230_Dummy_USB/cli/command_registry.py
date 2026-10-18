"""Single command catalogue for help, categories and tab completion."""

from __future__ import annotations

from typing import Dict, Iterable, List, Sequence, Tuple
from .gripper_settings import GRASP_PULSE_US, HAND_CLOSE_PULSE_US

from .command_spec import (
    CommandSpec,
    RISK_CONTROL,
    RISK_EMERGENCY,
    RISK_MAINTENANCE,
    RISK_MOTION,
    RISK_READ,
    TokenSpec,
    argument,
    literal,
)


CATEGORY_TITLES = {
    "system": "系统与连接",
    "robot": "机械臂高层控制",
    "calibration": "标定示教",
    "joint": "关节与电机",
    "maintenance": "高危维护",
    "vision": "K230 视觉",
    "developer": "终端与开发",
}

CATEGORY_ORDER = (
    "system", "robot", "calibration", "joint", "maintenance", "vision",
    "developer")

RISK_LABELS = {
    RISK_READ: "只读",
    RISK_CONTROL: "普通控制",
    RISK_MOTION: "运动授权",
    RISK_MAINTENANCE: "维护授权",
    RISK_EMERGENCY: "紧急操作",
}


def _spec(tokens, category, summary, *, description="", risk=RISK_READ,
          requires="", examples=(), python=(), hidden=False):
    return CommandSpec(
        tokens=tuple(tokens),
        category=category,
        summary=summary,
        description=description,
        risk=risk,
        requires=requires,
        examples=tuple(examples),
        python_completions=tuple(python),
        hidden=hidden,
    )


ON_OFF = ("on", "off")
JOINTS = ("0", "1", "2", "3", "4", "5", "6")
RGB_MODES = ("0", "1", "2", "3", "4", "5")
RGB_MODE_DESCRIPTION = (
    "0 彩色流动，1 白色渐变，2 白色闪动，3 红色，4 绿色，5 蓝色")


COMMAND_SPECS = (
    _spec((literal("help", aliases=("?", "帮助")),
           argument("主题", optional=True,
                    suggestions=CATEGORY_ORDER + ("all",),
                    description="分类、命令或完整命令路径")),
          "system", "显示总帮助、分类帮助或单条命令详情",
          examples=("help", "help robot", "help robot home")),
    _spec((literal("status"),), "system", "显示 K230、Dummy 与通信状态",
          python=("dc.status()",)),
    _spec((literal("stats"),), "system", "显示请求、成功、失败与最近错误",
          python=("dc.stats()",)),
    _spec((literal("info"),), "system", "读取序列号、主控温度和电压",
          requires="Dummy 在线", python=(
              "dc.device_info()", "dc.serial_number()",
              "dc.controller_temperature()", "dc.controller_voltage()")),
    _spec((literal("angles"),), "joint", "刷新并读取六个关节角度",
          requires="Dummy 在线", python=("dc.joint_angles()",)),
    _spec((literal("auth", aliases=("authorization",)),), "system",
          "显示运动与维护授权状态", python=("dc.authorization_status()",)),
    _spec((literal("debug"), argument("状态", suggestions=ON_OFF,
                                      description="on 开启，off 关闭")),
          "system", "开关 K230 详细协议日志", risk=RISK_CONTROL,
          python=("dc.debug(",)),
    _spec((literal("rgb"), argument("状态", suggestions=ON_OFF,
                                    description="on 开启，off 关闭")),
          "system", "开关 Dummy RGB", risk=RISK_CONTROL,
          requires="Dummy 在线", python=("dc.rgb_enable(",)),
    _spec((literal("rgb"), literal("mode"),
           argument("模式", suggestions=RGB_MODES,
                    description=RGB_MODE_DESCRIPTION,
                    range_text="0～5")),
          "system", "设置 Dummy 灯环模式",
          description=RGB_MODE_DESCRIPTION, risk=RISK_CONTROL,
          requires="Dummy 在线", python=("dc.rgb_mode(",)),
    _spec((literal("reconnect"),), "system", "让 K230 重新连接 Dummy",
          risk=RISK_CONTROL, python=("dc.reconnect()",)),
    _spec((literal("protocol"), literal("status")), "system",
          "查看协议快速启动缓存", python=("dc.protocol_cache_status()",)),
    _spec((literal("protocol"), literal("invalidate")), "system",
          "清除缓存，使下次连接执行完整协议校验", risk=RISK_CONTROL,
          python=("dc.invalidate_protocol_cache()",)),
    _spec((literal("reopen"),), "system", "重新打开电脑端串口",
          risk=RISK_CONTROL),
    _spec((literal("demo"),), "system", "显示全部日志颜色示例"),

    _spec((literal("motion"), literal("unlock"),
           argument("秒", optional=True, suggestions=("300",),
                    description="授权有效期", unit="秒",
                    range_text="10~3600")),
          "robot", "临时解锁机械臂运动接口", risk=RISK_MOTION,
          examples=("motion unlock", "motion unlock 300"),
          python=("dc.arm_motion(",)),
    _spec((literal("motion"), literal("lock")), "robot",
          "立即清除运动和维护授权", risk=RISK_CONTROL,
          python=("dc.disarm()",)),
    _spec((literal("emergency-stop"),), "robot",
          "发送整机失能命令并清除授权", risk=RISK_EMERGENCY,
          requires="Dummy 在线", python=("dc.emergency_stop()",)),
    _spec((literal("robot"),
           argument("操作", suggestions=("enable", "disable"),
                    description="enable 使能，disable 失能")),
          "robot", "整机使能或失能", risk=RISK_MOTION,
          requires="使能需要运动授权；失能不需要",
          python=("dc.robot_enable(",)),
    _spec((literal("robot"), literal("home", aliases=("homing",))),
          "robot", "机械臂回零", risk=RISK_MOTION,
          requires="运动授权", python=("dc.homing()",)),
    _spec((literal("robot"), literal("rest", aliases=("resting",))),
          "robot", "机械臂回到休眠姿态", risk=RISK_MOTION,
          requires="运动授权", python=("dc.resting()",)),
    _spec((literal("robot"), literal("speed"),
           argument("速度", description="关节速度", unit="度/秒",
                    range_text="0~100，不含 0")),
          "robot", "设置关节运动速度", risk=RISK_MOTION,
          requires="运动授权", python=("dc.set_joint_speed(",)),
    _spec((literal("robot"), literal("accel", aliases=("acceleration",)),
           argument("加速度", description="关节加速度百分比", unit="%",
                    range_text="0~100")),
          "robot", "设置关节加速度", risk=RISK_MOTION,
          requires="运动授权", python=("dc.set_joint_acc(",)),
    _spec((literal("robot"), literal("current-limit"),
           argument("电流上限", optional=True, suggestions=("1.5",),
                    description="J1～J6统一电流上限；省略时使用1.5A",
                    unit="A", range_text=">=0")),
          "maintenance", "统一设置六个关节电机的电流上限",
          risk=RISK_MAINTENANCE,
          requires="运动授权 + 维护授权；连接时会自动设置为1.5A",
          examples=("robot current-limit", "robot current-limit 1.5"),
          python=("dc.all_joint_current_limit(",)),
    _spec((literal("robot"), literal("mode"),
           argument("模式", suggestions=("1", "2", "3", "4"),
                    description="1顺序点位 2可中断点位 3连续轨迹 4电机调参",
                    range_text="1~4")),
          "robot", "设置机械臂命令模式", risk=RISK_MOTION,
          requires="模式 4 还需要维护授权",
          python=("dc.set_command_mode(",)),
    _spec((literal("movej", aliases=("move-j",)),
           argument("J1"), argument("J2"), argument("J3"),
           argument("J4"), argument("J5"), argument("J6")),
          "robot", "执行关节空间运动", risk=RISK_MOTION,
          requires="运动授权", examples=("movej 0 0 90 0 0 0",),
          python=("dc.move_j(",)),
    _spec((literal("movel", aliases=("move-l",)),
           argument("X"), argument("Y"), argument("Z"),
           argument("A"), argument("B"), argument("C")),
          "robot", "执行笛卡尔空间运动；XYZ=mm，ABC=度",
          risk=RISK_MOTION, requires="运动授权", python=("dc.move_l(",)),
    _spec((literal("hand"),
           argument("操作", suggestions=(
               "enable", "disable", "open", "close", "grasp", "status"))),
          "robot", "控制或查询K230本地PCA9685夹爪", risk=RISK_MOTION,
          description=("实际硬件为PCA9685 CH0；close使用%dus，空载开口估算约10mm；"
                       "grasp使用%dus；enable只初始化且不移动，"
                       "disable会关闭PWM并解除保持力") %
                      (HAND_CLOSE_PULSE_US, GRASP_PULSE_US),
          requires="除status外均需要运动授权",
          examples=("hand status", "hand grasp", "hand open")),
    _spec((literal("hand"), literal("angle"),
           argument("角度", unit="度", range_text="0~30")),
          "robot", "设置K230本地夹爪角度；0闭合，30最大张开",
          description="线性映射到700~2000us",
          risk=RISK_MOTION, requires="运动授权",
          examples=("hand angle 0", "hand angle 30")),
    _spec((literal("hand"), literal("pulse"),
           argument("脉宽", unit="us", range_text="700~2000")),
          "robot", "设置K230本地夹爪脉宽；数值越小闭合越深",
          description=("hand close=%dus（空载开口估算约10mm）；"
                       "hand grasp=%dus（实测开口约45-50mm）") %
                      (HAND_CLOSE_PULSE_US, GRASP_PULSE_US),
          risk=RISK_MOTION, requires="运动授权",
          examples=("hand pulse 1700",)),
    _spec((literal("dummy-hand", aliases=("can-hand",)),
           argument("操作", suggestions=("enable", "disable"))),
          "maintenance", "控制Dummy固件CAN手爪端点（当前机器未接此手爪）",
          risk=RISK_MOTION, requires="运动授权", hidden=True,
          python=("dc.hand_enable(",)),
    _spec((literal("dummy-hand", aliases=("can-hand",)), literal("angle"),
           argument("角度", unit="度", range_text="0~30")),
          "maintenance", "设置Dummy固件CAN手爪端点角度",
          risk=RISK_MOTION, requires="运动授权", hidden=True,
          python=("dc.hand_angle(",)),
    _spec((literal("dummy-hand", aliases=("can-hand",)),
           literal("current", aliases=("current-limit",)),
           argument("上限", range_text="0~1")),
          "maintenance", "设置Dummy固件CAN手爪端点电流上限",
          risk=RISK_MOTION, requires="运动授权", hidden=True,
          python=("dc.hand_current_limit(",)),

    _spec((literal("teach"), literal("start")), "calibration",
          "建立手眼标定点动会话；只读取当前姿态，不运动",
          description="位置闭环点动，不是动力学重力补偿；不会写电机参数",
          requires="Dummy 在线",
          python=("ct.start()",)),
    _spec((literal("teach"), literal("status")), "calibration",
          "查看标定点动会话状态", python=("ct.status()",)),
    _spec((literal("teach"), literal("angles")), "calibration",
          "读取当前六轴角，供触点记录使用", requires="Dummy 在线",
          python=("ct.angles()",)),
    _spec((literal("teach"), literal("close")), "calibration",
          "关闭点动会话；机械臂继续保持当前位置", risk=RISK_CONTROL,
          python=("ct.close()",)),

    _spec((literal("tcp-cal", aliases=("tcpcal",)),
           literal("start"),
           argument("长度", optional=True, suggestions=("170.5",),
                    description="机械臂末端到工具作用中心的名义长度",
                    unit="mm", range_text="20~300")),
          "calibration", "新建六姿态同点 TCP 枢轴标定会话",
          description=("只建立会话，不运动；六个姿态必须由同一工具尖端接触"
                       "同一个固定凹点"), risk=RISK_CONTROL,
          requires="Dummy 在线；指针已牢固夹紧",
          examples=("tcp-cal start 170.5",), python=("tc.start(",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)),
           literal("restart"),
           argument("长度", optional=True, suggestions=("170.5",),
                    unit="mm", range_text="20~300")),
          "calibration", "废弃当前进度并重建 TCP 标定会话",
          description="会覆盖板载当前会话记录，但不会运动机械臂",
          risk=RISK_CONTROL, examples=("tcp-cal restart 170.5",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)),
           literal("capture"),
           argument("序号", optional=True,
                    suggestions=("1", "2", "3", "4", "5", "6"),
                    range_text="1~6")),
          "calibration", "等待稳定并连续读取三次关节角，记录一个姿态",
          description=("不运动机械臂；不写序号时自动填入下一空位。"
                       "第六次记录后自动拟合"),
          risk=RISK_CONTROL,
          requires="同一工具尖端已人工对准同一固定凹点",
          examples=("tcp-cal capture", "tcp-cal capture 3"),
          python=("tc.capture(",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)),
           literal("length"),
           argument("长度", suggestions=("170.5",), unit="mm",
                    range_text="20~300")),
          "calibration", "调整末端到作用中心的名义长度",
          description="保留已有姿态；重新求解后检查拟合长度与设定长度差值",
          risk=RISK_CONTROL, examples=("tcp-cal length 170.5",),
          python=("tc.set_length(",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)),
           literal("drop"),
           argument("序号", suggestions=("1", "2", "3", "4", "5", "6"),
                    range_text="1~6")),
          "calibration", "删除指定错误姿态，随后可重新采集",
          risk=RISK_CONTROL, examples=("tcp-cal drop 3",),
          python=("tc.drop(",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("status")),
          "calibration", "查看六姿态采集进度与名义长度",
          python=("tc.status()",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("solve")),
          "calibration", "拟合三维 TCP 并执行质量验收",
          description="检查姿态跨度、条件数、RMS、最大残差和长度一致性",
          risk=RISK_CONTROL,
          python=("tc.solve()",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("result")),
          "calibration", "显示最近一次 TCP 拟合结果",
          python=("tc.result()",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)),
           literal("compensate"),
           argument("J2补偿", suggestions=("-2.14",), unit="deg",
                    range_text="-10~10"),
           argument("J3补偿", suggestions=("0.44",), unit="deg",
                    range_text="-10~10"),
           argument("J4补偿", suggestions=("3.48",), unit="deg",
                    range_text="-10~10"),
           argument("J5补偿", suggestions=("-1.55",), unit="deg",
                    range_text="-10~10"),
           argument("长度", optional=True, suggestions=("170.5",),
                    unit="mm", range_text="20~300")),
          "calibration", "建立未激活的实机关节零位补偿候选",
          description=("用现有六姿态重新拟合TCP；候选单独保存，不会写入"
                       "机械臂固件或全局运动学"), risk=RISK_CONTROL,
          examples=("tcp-cal compensate -2.14 0.44 3.48 -1.55 170.5",),
          python=("tc.compensate(",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("verify")),
          "calibration", "记录一个新姿态，独立验证补偿候选",
          description="至少三个未参与拟合的新姿态；只读关节角，不运动",
          risk=RISK_CONTROL,
          requires="指针尖端已人工对准原固定凹点",
          python=("tc.verify()",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("candidate")),
          "calibration", "查看补偿候选及独立验证状态",
          python=("tc.candidate()",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("verify-reset")),
          "calibration", "清空独立验证样本但保留候选",
          risk=RISK_CONTROL, python=("tc.verify_reset()",)),
    _spec((literal("tcp-cal", aliases=("tcpcal",)), literal("abort")),
          "calibration", "中止当前标定并保留板载记录",
          risk=RISK_CONTROL, python=("tc.abort()",)),

    _spec((literal("joint"),
           argument("号", suggestions=JOINTS,
                    description="0=joint_all，1~6=单轴"),
           literal("angle"),
           argument("refresh", optional=True, suggestions=("refresh",),
                    description="先要求电机刷新角度")),
          "joint", "读取关节角度", requires="Dummy 在线",
          python=("dc.joint_angle(",)),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           literal("temperature", aliases=("temp",))),
          "joint", "读取关节电机温度", requires="Dummy 在线",
          python=("dc.joint_temperature(",)),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           literal("update")), "joint", "刷新关节角度缓存",
          risk=RISK_CONTROL, requires="Dummy 在线",
          python=("dc.joint_update_angle(",)),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           argument("操作", suggestions=("enable", "disable"))),
          "joint", "单轴或全部关节使能/失能", risk=RISK_MOTION,
          requires="使能需要运动授权", python=("dc.joint_enable(",)),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           literal("position-time"), argument("位置"),
           argument("速度限制", range_text=">=0")),
          "joint", "设置目标位置和速度限制", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权",
          python=("dc.joint_position_with_time(",)),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           argument("操作", suggestions=("position", "velocity", "current")),
           argument("值")),
          "joint", "直接设置位置、速度或电流", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权",
          python=("dc.joint_position(", "dc.joint_velocity(",
                  "dc.joint_current(")),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           argument("操作", suggestions=("velocity-limit", "current-limit",
                                          "acceleration")),
           argument("值", range_text=">=0")),
          "joint", "设置速度、电流上限或电机加速度",
          risk=RISK_MAINTENANCE, requires="运动授权和维护授权",
          python=("dc.joint_velocity_limit(", "dc.joint_current_limit(",
                  "dc.joint_acceleration(")),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           argument("操作", suggestions=("temperature-monitor",
                                          "enable-on-boot", "stall-protect")),
           argument("状态", suggestions=ON_OFF)),
          "maintenance", "修改温度监控、开机使能或堵转保护",
          risk=RISK_MAINTENANCE, requires="运动授权和维护授权",
          python=("dc.joint_temperature_monitor(",
                  "dc.joint_enable_on_boot(", "dc.joint_stall_protect(")),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           literal("node-id"),
           argument("节点ID", range_text="0~15")),
          "maintenance", "修改电机节点 ID", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权", python=("dc.joint_node_id(",)),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           argument("参数", suggestions=("dce-kp", "dce-kv", "dce-ki",
                                         "dce-kd")),
           argument("值", range_text="int32")),
          "maintenance", "设置电机 DCE 参数", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权",
          python=("dc.joint_dce_kp(", "dc.joint_dce_kv(",
                  "dc.joint_dce_ki(", "dc.joint_dce_kd(")),
    _spec((literal("joint"), argument("号", suggestions=JOINTS),
           argument("操作", suggestions=("apply-home-offset", "calibrate",
                                          "erase-configs", "reboot"))),
          "maintenance", "执行单关节零点、校准、擦除或重启操作",
          risk=RISK_MAINTENANCE, requires="运动授权和维护授权",
          python=("dc.joint_apply_home_offset(", "dc.joint_calibrate(",
                  "dc.joint_erase_configs(", "dc.joint_reboot(")),
    _spec((literal("maintenance"), literal("unlock"),
           argument("秒", optional=True, suggestions=("120",),
                    unit="秒", range_text="10~600")),
          "maintenance", "二次解锁高危维护接口",
          risk=RISK_MAINTENANCE, requires="必须先解锁运动接口",
          python=("dc.arm_maintenance(",)),
    _spec((literal("robot"), literal("calibrate-home")), "maintenance",
          "执行全机零点校准，设备可能重启", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权",
          python=("dc.calibrate_home_offset()",)),
    _spec((literal("robot"), literal("reboot")), "maintenance",
          "重启 Dummy 主控", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权", python=("dc.reboot_dummy()",)),
    _spec((literal("tuning"), literal("freq-amp"),
           argument("频率", unit="Hz", range_text="0.1~5"),
           argument("幅度", unit="度", range_text="1~50")),
          "maintenance", "设置电机正弦调参频率和幅度",
          risk=RISK_MAINTENANCE, requires="运动授权和维护授权",
          python=("dc.tuning_freq_amp(",)),
    _spec((literal("tuning"), literal("flag"),
           argument("位掩码", range_text="0~63")),
          "maintenance", "设置电机调参位掩码", risk=RISK_MAINTENANCE,
          requires="运动授权和维护授权", python=("dc.tuning_flag(",)),

    _spec((literal("vision"), literal("start")), "vision",
          "后台启动视觉服务，保持当前夹爪状态", risk=RISK_CONTROL,
          requires="相机与视觉脚本可用"),
    _spec((literal("vision"), literal("stop")), "vision",
          "停止视觉并释放相机资源，保持夹爪 PWM", risk=RISK_CONTROL),
    _spec((literal("vision"), literal("status")), "vision",
          "显示视觉服务状态、帧率和当前目标"),
    _spec((literal("grasp"), argument("颜色", suggestions=("red", "blue", "skin", "yellow", "green"),
                                      description="25 mm 方块颜色；支持中文颜色名")),
          "vision", "寻找指定颜色方块并抓取抬升", risk=RISK_MOTION,
          description=("当前画面未锁定时依次搜索八处相机观察位，锁定六帧完整目标并拟合顶面中心；"
                       "接近、下降、抬升各使用一次 MoveJ。Ctrl+C 中止后续动作并尝试保持位置。"),
          requires="夹爪已张开、工作区清空、当前 TCP 与实测碰撞包络通过验收；板外抓取使用 grasp override；用 grasp status 查看",
          examples=("grasp yellow", "grasp 红色")),
    _spec((literal("grasp"), literal("preview"),
           argument("颜色", suggestions=("red", "blue", "skin", "yellow", "green"))),
          "vision", "在当前相机位识别并预览抓取计划，不发送运动或夹爪命令",
          description="启动只读视觉并定位指定颜色的 25 mm 方块；可预览板边 30 mm 内的同高桌面目标，预览不移动相机。",
          examples=("grasp preview yellow",)),
    _spec((literal("grasp"), literal("override"),
           argument("颜色", suggestions=("red", "blue", "skin", "yellow", "green")),
           argument("J1"), argument("J2"), argument("J3"),
           argument("J4"), argument("J5"), argument("J6")),
          "vision", "抓取、搬运到 MoveJ 目标、松爪、停止视觉并回 resting", risk=RISK_MOTION,
          description=("六轴参数是松爪时的关节角（度）；下探/抬升 10°/s，空爪移动 20°/s，"
                       "带物搬运 15°/s，相机观察/复查 10°/s。"
                       "可搜索板边 30 mm 内的同高桌面物块，板外抓取仍须通过路径预检。"
                       "先检查放置位和全程扫掠；板外目标可用，但外部接收面未标定；"
                       "松爪后停止视觉并回到 resting。"),
          requires="夹爪张开、桌面清空、当前板标定有效；明确接受包络尚未全域实测",
          examples=("grasp override yellow -8 45 85 2.74 10 0",)),
    _spec((literal("grasp"), literal("servo"),
           argument("颜色", suggestions=("red", "blue", "skin", "yellow", "green")),
           argument("J1"), argument("J2"), argument("J3"),
           argument("J4"), argument("J5"), argument("J6")),
          "vision", "同 grasp override，但用视觉伺服斜向接近：一路看着方块闭环到夹取位再闭合", risk=RISK_MOTION,
          description=("视觉伺服斜向接近：主观察位定位后，TCP 从方块后上方沿斜线、末段水平推进到夹取位，每 5 mm 停下看一次并修正"
                       "（逐点 5°/s），目标是“夹正方块”的参考帧；在夹取位收敛才闭合，否则原路退回、不闭合。"
                       "方块须在纸面内、偏航 ≤ 10°（实机只验证过 ≤ 3°），纸面靠底座一侧与边角走不了。"
                       "抬升、复查、搬运、松爪与 grasp override 相同。"),
          requires="同 grasp override；另需参考帧 calibration_data/results/approach_servo_reference.json",
          examples=("grasp servo red -8 45 85 2.74 10 0",)),
    _spec((literal("grasp"), literal("status")), "vision",
          "离线查看自主抓取验收状态，不连接或控制机械臂"),
    _spec((literal("grasp6d"), literal("preview")), "vision",
          "用现有 Vision 原图同帧计算黄块与纸面 6D 几何预览；只读、不运动",
          requires="Vision 已运行、贴码黄块和至少 8 个纸面标记清晰入画",
          examples=("grasp6d preview",)),
    _spec((literal("grasp6d"), literal("status")), "vision",
          "离线查看 6D 抓取的实际验收门槛，不连接设备",
          examples=("grasp6d status",)),

    _spec((literal("repl"), literal("cancel")), "developer",
          "向 CanMV REPL 发送 Ctrl+C，清除续行或阻塞状态",
          risk=RISK_CONTROL),
    _spec((literal("py"), argument("Python代码")), "developer",
          "直接向 CanMV REPL 发送一行 Python；仅供诊断",
          risk=RISK_MAINTENANCE),
    _spec((literal("clear", aliases=("cls", "清屏")),), "developer",
          "清空电脑端终端显示"),
    _spec((literal("exit", aliases=("quit", "退出")),), "developer",
          "退出 CLI 并释放串口"),
)


EXTRA_PYTHON_COMPLETIONS = (
    "dc.help()",
)


class CommandRegistry:
    """Read-only command catalogue used by the presentation layer."""

    def __init__(self, specs: Sequence[CommandSpec]):
        self.specs = tuple(specs)

    @property
    def top_level(self) -> Tuple[str, ...]:
        values = []
        for spec in self.specs:
            if spec.hidden or not spec.tokens:
                continue
            token = spec.tokens[0]
            if not token.argument and token.value not in values:
                values.append(token.value)
        return tuple(values)

    @property
    def python_completions(self) -> Tuple[str, ...]:
        values = list(EXTRA_PYTHON_COMPLETIONS)
        for spec in self.specs:
            for value in spec.python_completions:
                if value not in values:
                    values.append(value)
        return tuple(values)

    @property
    def help_topics(self) -> Tuple[str, ...]:
        values = []
        for value in CATEGORY_ORDER + ("all",) + self.top_level:
            if value not in values:
                values.append(value)
        return tuple(values)

    def completion_choices(self, context: Sequence[str]) -> Tuple[str, ...]:
        """Return valid next-token candidates for a completed context."""

        lowered = tuple(token.lower() for token in context)
        candidates: List[str] = []
        for spec in self.specs:
            if spec.hidden or len(lowered) >= len(spec.tokens):
                continue
            if not self._matches_prefix(spec.tokens, lowered):
                continue
            for value in spec.tokens[len(lowered)].completion_values():
                if value not in candidates:
                    candidates.append(value)
        return tuple(candidates)

    @staticmethod
    def _matches_prefix(pattern: Sequence[TokenSpec],
                        words: Sequence[str]) -> bool:
        return all(pattern[index].matches(word)
                   for index, word in enumerate(words))

    def is_help_topic(self, topic: str) -> bool:
        query = tuple(topic.lower().split())
        if not query or query == ("all",):
            return True
        if len(query) == 1 and query[0] in CATEGORY_TITLES:
            return True
        return bool(self._matching_specs(query))

    def _matching_specs(self, query: Sequence[str]) -> Tuple[CommandSpec, ...]:
        result = []
        for spec in self.specs:
            if spec.hidden or len(query) > len(spec.tokens):
                continue
            if self._matches_prefix(spec.tokens, query):
                result.append(spec)
        return tuple(result)

    def render_help(self, topic: str = "") -> str:
        query_text = " ".join(str(topic).strip().lower().split())
        if not query_text:
            return self._render_overview()
        if query_text == "all":
            return "\n\n".join(
                self._render_category(category) for category in CATEGORY_ORDER)
        if query_text in CATEGORY_TITLES:
            return self._render_category(query_text)

        matches = self._matching_specs(tuple(query_text.split()))
        if not matches:
            return "未知帮助主题：%s\n可用分类：%s" % (
                query_text, "、".join(CATEGORY_ORDER))
        # A generic grammar such as ``robot <操作>`` can overlap a more
        # specific one such as ``robot speed``.  Prefer the record containing
        # the most matching literal tokens so exact command help wins.
        query = tuple(query_text.split())
        scores = {
            spec: sum(1 for index in range(len(query))
                      if not spec.tokens[index].argument)
            for spec in matches
        }
        best_score = max(scores.values())
        matches = tuple(spec for spec in matches
                        if scores[spec] == best_score)
        if len(matches) == 1:
            return self._render_detail(matches[0])
        return self._render_list(
            "匹配命令：%s" % query_text, matches,
            footer="输入 help <完整命令> 查看参数和风险说明。")

    def _render_overview(self) -> str:
        lines = [
            "Dummy Robot CLI 命令帮助",
            "",
            "分类：",
        ]
        for category in CATEGORY_ORDER:
            count = sum(1 for spec in self.specs
                        if spec.category == category and not spec.hidden)
            lines.append("  %-12s %-16s %d 条命令" % (
                category, CATEGORY_TITLES[category], count))
        lines.extend((
            "",
            "常用命令：",
            "  status                       显示 K230、Dummy 与通信状态",
            "  info                         读取设备基础信息",
            "  angles                       读取六个关节角度",
            "  motion unlock [秒]           临时解锁运动接口",
            "  emergency-stop               发送整机失能命令",
            "  vision status                查看视觉服务状态",
            "  grasp preview yellow         预览黄色方块抓取位置",
            "  grasp6d preview              同帧纸面 6D 只读预览",
            "  grasp yellow                 自主抓取（须通过验收门）",
            "  grasp override yellow -8 45 85 2.74 10 0  搬运到六轴角度后松爪并回位",
            "  grasp servo red -8 45 85 2.74 10 0       同上，视觉伺服斜向接近",
            "",
            "帮助用法：",
            "  help <分类>                  例如 help robot",
            "  help <命令>                  例如 help movej",
            "  help <完整命令>              例如 help robot speed",
            "  help all                     显示全部命令",
            "",
            "输入命令的一部分后按 Tab 自动补全；再次按 Tab 显示候选。",
            "启动、查看帮助和补全不会向机械臂发送控制命令。",
        ))
        return "\n".join(lines)

    def _render_category(self, category: str) -> str:
        specs = tuple(spec for spec in self.specs
                      if spec.category == category and not spec.hidden)
        warning = ""
        if category == "maintenance":
            warning = "高危维护命令会修改参数、零点或设备配置。"
        return self._render_list(
            "%s（%s）" % (CATEGORY_TITLES[category], category),
            specs,
            footer=warning or "输入 help <完整命令> 查看参数、范围和风险。",
        )

    @staticmethod
    def _render_list(title: str, specs: Iterable[CommandSpec],
                     footer: str = "") -> str:
        lines = [title, ""]
        for spec in specs:
            lines.append("  %-38s %s" % (spec.usage, spec.summary))
        if footer:
            lines.extend(("", footer))
        return "\n".join(lines)

    @staticmethod
    def _render_detail(spec: CommandSpec) -> str:
        lines = [
            "命令：%s" % spec.usage,
            "分类：%s" % CATEGORY_TITLES.get(spec.category, spec.category),
            "风险：%s" % RISK_LABELS.get(spec.risk, spec.risk),
            "说明：%s" % (spec.description or spec.summary),
        ]
        if spec.requires:
            lines.append("前置条件：%s" % spec.requires)
        if spec.arguments:
            lines.extend(("", "参数："))
            for item in spec.arguments:
                details = item.description or "用户输入参数"
                qualifiers = []
                if item.range_text:
                    qualifiers.append("范围=%s" % item.range_text)
                if item.unit:
                    qualifiers.append("单位=%s" % item.unit)
                if item.optional:
                    qualifiers.append("可选")
                if item.suggestions:
                    qualifiers.append("候选=%s" % "/".join(item.suggestions))
                if qualifiers:
                    details += "（%s）" % "，".join(qualifiers)
                lines.append("  %-12s %s" % (item.render(), details))
        if spec.examples:
            lines.extend(("", "示例："))
            lines.extend("  %s" % example for example in spec.examples)
        return "\n".join(lines)


DEFAULT_REGISTRY = CommandRegistry(COMMAND_SPECS)


def help_text(topic: str = "") -> str:
    return DEFAULT_REGISTRY.render_help(topic)
