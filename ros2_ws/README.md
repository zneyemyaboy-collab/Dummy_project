# Dummy V2 与 ROS 2

**12 月 31 日更新**　[双 USB 至 ROS 2 的延迟、实测与回退方法](bridge_latency_1231/README.md)。

**12 月 31 日更新**　[俯视复位后双 USB 连续启停及三机自动休眠通过](dualcdc_1230/restart_1231/README.md)。

[双 USB 图传与腕部改版验收](dualcdc_1230/README.md)

[现有接线下的无线图传复测与取舍](wifi_check_1230/README.md) · [五分钟休眠与唤醒](idle_300/README.md)

**双相机实时观察**　[延迟修复、实机复测与只读启动](latency_20261230/README.md) · [此前收包时刻配对基线](acceptance_live_20261230/README.md)

> 最新实机进展见[独立使能与 J1 往返验收](native_ref/commission/README.md)。Windows 直连已完成一次 J1 试动，ROS 2 动作接口仍只通过模拟验证。下方为前一阶段记录。

**直连运动驱动**　[开发和验收记录](native_ref/README.md)包含 MoveIt 六轴模拟、取消与超时测试。真机只读，直连写入未上机验证。

**只读显示入口**　[电脑直连验收与启动](migration_20261230/直连验收与启动.md)提供实测数据、RViz 截图、命令及限制。

Windows 通过 REF Native Interface 读取 STM32，虚拟机 SwitchPi_dummy 在独立工作区 ~/dummy_ros2_1230 运行 ROS 2 Humble。使用 /dummy_observe 和 /dummy_replay 隔离实测与记录。真实主控目前只做观察，原 K230 连接拓扑和执行节点另行验证。

- 底座 Type-C 保持能枚举 1209:0D32 的方向。无需把设备转交给虚拟机。
- 轨迹桥和夹爪不再自动解锁或使能。模拟 action 改在 dummy_sim_controller 下，模拟夹爪独立在 /dummy_sim 下。开启真机共享夹爪需要显式配置，不能同时运行独占串口的其他程序。
- SRDF 的 home、resting 与 REF 一致，旧观察位重命名为 observation。原工作区中的 MoveIt 执行数据属于旧软件与接线。

## 2026 年 11 月历史记录

下文保留旧版原理、基准与实验过程。参数、端口、保护逻辑及联调流程均以当前入口和源码为准。旧工程启动示例已撤下，以免与新接线混用。


Ubuntu 22.04 + ROS 2 Humble（VirtualBox 虚拟机 `SwitchPi_dummy`）上的移植工作区。
真机和板端固件保持原样，ROS 2 只替换上位机。

状态：**旧版曾跑通「MoveIt 规划 → 真机执行」闭环**（2026-11-11，方案 A）。

## 架构

```
MoveIt2 (move_group)
   │  FollowJointTrajectory action
   ▼
dummy_driver/trajectory_bridge        ← PC 侧控制循环（12 Hz）
   │  REPL over USB CDC 115200
   ▼
K230 (CanMV MicroPython)  ──USB──▶  主控 STM32
   │  流式接口 200 Hz 外推、限速限加速度、300 ms 看门狗
   └─ 关节角（度）回读 ──▶ /joint_states
```

安全层没有搬到 ROS 2：关节限位、碰撞包络、看门狗减速停车仍在 K230 与主控里。
ROS 2 侧只做「把 MoveIt 的航点按时钟喂进去」。

## 三个包

### dummy_description

- `urdf/dummy_v2b_k230.urdf`：默认模型，外观与上位机工作台一致（V2 视频款）。
  网格来自 `workbench/assets/dummy_v2b`（`cad_build` 从 Dummy-B v2 装配体 STEP 切出的
  28 个分连杆网格），由 `python -m workbench.urdf_export_v2b` 导出，按 60 万面预算减面。
  焊接前必须丢掉 PLY 里的顶点法线再用 `merge_vertices(merge_norm=False)`：否则折边两侧
  法线不同、接缝顶点合不上，减面会把接缝拉开成麻点和破洞（2026-11-11 修复）。
- `urdf/dummy_v2_k230.urdf`：外壳件版本（ROS 描述包里的 STL），只作对照。
- `launch/display.launch.py`：`urdf`（默认 `dummy_v2b_k230.urdf`）、`rviz`、`joint_states`。

### dummy_driver

| 文件 | 作用 |
| --- | --- |
| `board.py` | REPL 客户端 `BoardLink`：进友好 REPL（`\x03\x03\x02\r\n`）、带标记的 `eval`/`exec_source`、分块慢写 |
| `joint_state_node.py` | `board_bridge`：只读轮询 → `/joint_states`（10 Hz 目标，实测 2.5 Hz） |
| `trajectory_bridge.py` | `FollowJointTrajectory` 动作服务器，方案 A 的核心 |
| `fake_joint_states.py` | 无硬件时的假状态发布 |

`trajectory_bridge` 参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `port` | `/dev/ttyACM1` | K230 主控通道 |
| `action_name` | `dummy_arm_controller/follow_joint_trajectory` | |
| `control_hz` | `12.0` | 一次 REPL 往返约 70 ms，20 Hz 跟不上 |
| `max_vel_deg_s` / `max_acc_deg_s2` | `20` / `80` | 板端流式限速 |
| `stream_timeout_ms` | `300` | 主控看门狗 |
| `limits_margin_deg` | `1` | 目标统一夹到「限位 ± 1°」 |
| `enable_settle_s` | `0.8` | 使能后等主控真正切态再 `begin()` |
| `begin_retries` | `4` | `begin()` 被拒时重试 |
| `dry_run` / `allow_motion` | `true` / `false` | 真动臂必须两个都放开 |

要点：

- 每条下发的语句必须用 `\r\n` 结尾——MicroPython 友好 REPL 会把裸 `\n` 当无效字符丢掉。
- `StreamSession.begin()` 要求「已使能、静止、点位模式」；使能 ACK 回来时主控还没切态，
  所以要隔 0.8 s 再 begin，失败重试。
- `StreamSession.exchange(q)` 的 `q` 超出 `JOINT_LIMITS_DEG` 会直接抛 `ValueError`。
- 轨迹结束后再固定喂 2 s 同一目标：会话一关主控就按限速减速，还在追赶就会停在半路。

### dummy_moveit_config

- `config/dummy_v2_k230.srdf`：group `dummy_arm`（chain base→link6）、`home`/`resting` 命名位姿。
- `config/kinematics.yaml`：KDL，search 0.005 s、timeout 0.05 s。
- `config/joint_limits.yaml`：0.5236 rad/s、2.0944 rad/s²（沿用主动臂跟随默认 30°/s、120°/s²）。
- `launch/demo.launch.py`：`rviz`、`fake_joints`、`board`、`allow_motion` 四个开关；
  `board:=true` 时同时起 `trajectory_bridge`。

## 实测数据（2026-11-11）

| 项目 | 结果 |
| --- | --- |
| URDF 与固件正解 | 固件 `(86.107, 0.000, 142.796) mm` vs tf `base→tcp (0.086, 0.000, 0.143) m` → 差 <1 mm |
| MoveIt 规划 | 98–101 点 / 9.6–10 s（速度缩放 0.1） |
| 轨迹桥 12 Hz | 118–120 个周期、被拒 0 次、最大滞后 **67–104 ms** |
| 20 Hz 对照组 | 129 个周期、最大滞后 **3203 ms**（每 tick ~70 ms > 50 ms 周期） |
| 双向试动 J1 | −20° → 实测 −19.82°；+10° → 实测 9.38°（差值来自 MoveIt 关节目标容差 ±1°，非执行误差） |
| `/joint_states` | 空闲约 2.5 Hz（每次读约 70 ms）；执行中每周期发布 |

## P0：抓取最小闭环（离线已验证）

链路：`/target_pose` → `/compute_ik`（悬停位）→ 关节空间梯形插值 → `/compute_cartesian_path`
（下探 / 抬升）→ `dummy_arm_controller/follow_joint_trajectory` → 夹爪服务。

| 文件 | 作用 |
| --- | --- |
| `grasp_geometry.py` | 纯几何：`quaternion_down`、`grasp_waypoints`（上方/抓取/抬升）、`joint_move_duration`、`trapezoid_fraction`（不依赖 rclpy，可直接 pytest） |
| `gripper_node.py` | `/gripper/open`、`/gripper/close`、`/gripper/status`（`std_srvs/Trigger`）；`close_pulse_us=1100`（2026-10-14 标定：1300 夹不住 25 mm 方块） |
| `grasp_node.py` | `/target_pose` + `/grasp/run`、`/grasp/stop`：上方 60 mm → 下探 → 合爪 → 抬 50 mm |
| `launch/grasp.launch.py` | 起 gripper_node + grasp_node，参数 `port`/`dry_run`/`allow_gripper`/`allow_motion` |

实测（2026-11-12，离线）：目标 `(0.20, 0, 0.03)` → 悬停位 IK `(-0.0, 18.0, 78.3, 0.0, 83.7, -0.0)°`
→ 关节空间 83.7°（21.2 s，4.0°/s 峰速）→ 下探 14 点 100% → 夹爪 `dry_run` →
抬升 12 点 100% → `抓取完成`。`move_group` 全程存活（早先的 `exit code -11`
是多轮测试重叠、旧进程按原偏移写回截断日志造成的假象）。

注意：

- 悬停位走 `compute_ik` + 关节空间插值，**这条腿不做碰撞检查**；下探/抬升是笛卡尔直线。
- 真实运动必须 `trajectory_bridge` 与 `grasp_node` 都显式 `allow_motion:=true`；夹爪还要 `allow_gripper:=true`。
- 虚拟机偶发整机冻结 5–10 s（心跳脚本可复现），此时 dry_run 的反馈周期会被拉长，
  但总时长仍按轨迹时间结束；这是宿主内存吃紧导致的暂停，不是节点问题。

## 已知限制 / 下一步

1. **方案 B：板端回放**。把轨迹点 paste 到 K230，由板端 50 Hz 本地喂主控，
   去掉 PC 串口往返抖动（与 `tools/servo/tele_stream.py` 同款做法）。
2. `/joint_states` 空闲只有 2.5 Hz，MoveIt 取 start state 会比较慢；可再优化读取路径。
3. 观察 RViz 需要真实 X 会话（虚拟机以 GUI 方式启动，`DISPLAY=:1`）。
4. MoveIt 的关节目标容差 ±1° 会让末态与目标差个零点几度，属正常。

## 显示性能（2026-11-11 实测）

RViz 帧率随「面数预算 / 渲染后端」变化（`display.rviz` 默认视角，状态栏读数）：

| 面数 | 软件 GL（llvmpipe） | 硬件 GL（vmwgfx） |
| --- | --- | --- |
| 15 万 | 12 fps | 31 fps |
| 60 万 | 6 fps | 24 fps 静置 / 21 fps 连续刷新 |

软件渲染时约 55 ms/帧是固定开销，降到 15 万面也只有 12 fps——**瓶颈不只是三角形数量**。
打开虚拟机 3D 加速后 60 万面即可稳定 20 fps 以上，因此最终选 60 万面（细节优先）。
`LIBGL_ALWAYS_SOFTWARE=1` 只是没有 3D 加速时的兜底，不要默认打开。

## 旧虚拟机环境（USB 自动捕获现已关闭）

- VirtualBox 7.1.18，`SwitchPi_dummy`（Ubuntu 22.04.2，ROS 2 Humble）
- **2 vCPU / 2 GB**：8 vCPU 在 NEM（主机开 Hyper-V）下会挂死在启动画面
- 显卡 VMSVGA + **3D 加速开启**（Guest Additions 7.1.18，GL 4.1 / `vmwgfx_dri.so`）；
  关闭 3D 加速会退回 llvmpipe，RViz 帧率掉到 1/4（见上一节）
- SSH：`ssh -p 6022 -i ~/.ssh/dummy_vm liyq@127.0.0.1`
- USB 直通 CH342 `1a86:55d2` → `/dev/ttyACM0`（A 口）、`/dev/ttyACM1`（B 口 = K230 主控）
- 共享目录 `/media/sf_DummyShare` ↔ Windows `DummyShare`
- ttyACM1 被虚拟机占用期间，Windows 工作台连不上 COM11
