# Dummy V2 · REF 直连运动驱动验收

> [驱动台架预检与响应对照](motion_check_1231/drive_bench/台架预检.html)标记了模拟漏检和独立实物验收的缺口。本阶段没有实体动作。

> [REF 分阶段回位 · 隔离测试固件验收](motion_check_1231/ref_return_lab/README.md)。仅离线测试，未连接实物。

> [启动限速和分阶段回位的离线复核](motion_check_1231/startup/回位复核.html)保留实际开始时的姿态拒绝结果。

> 2026-12-31 已刷写 [REF 流式收尾限速修复](motion_check_1231/rearm/README.md)，本轮结束时仍为失能。上次 J1 实机记录只适用于该次现场条件。

> 早前实机进展见[独立使能与 J1 往返验收](commission/README.md)。Windows 直连已完成一次 J1 试动，ROS 2 动作接口仍只通过模拟验证。下方为前一阶段记录。

**Motion driver 已实现，真机只读，实际运动未验收。** 本轮在 Windows 上直读 STM32F405，在 Ubuntu 22.04 的 ROS 2 Humble 中验证动作接口。MoveIt 生成的同一条六轴轨迹在 Ubuntu 内的固件模型上连续四次通过。跨系统传递控制确认时出现过超时，当前不建议用这条跨系统链路控制实体机械臂。

## 真机核查

- REF Native Interface 1209:0D32，USB 和 Fibre 序列号均为 315934803433。目录 23,574 字节，353 个端点，CRC 0x4C7E，目录摘要与已刷写固件一致。电脑独占接口 2 的 Bulk 端点。在这条路径上无需打开 COM8、COM11 或 ST-LINK。
- [首次核查](../migration_20261230/native_precheck.json)得到 36 个连续状态包。[结束前复核](device-readonly.json)再取 12 帧，运动包计数为 0。末次主控清醒、失能、流式空闲、故障码 0，六轴最旧反馈 9 ms。J2 为 −77.8481°，J3 为 182.6865°。失能、未全部到位及越限均会阻止进入流式控制，原始角度未被改写。
- 此处的末值只代表读取时刻。没有发使能、运动、失能、复位、零点、夹爪或参数写入。未修改主控固件和板端文件。

## 验收证据

| 测试 | 结果 | 记录 |
|---|---|---|
| MoveIt 离线规划 | 从固件 Resting 生成 9 个点，约 0.750 秒，六轴均有变化。只规划，未执行真实动作 | [规划结果](direct-plan-summary.log) · [轨迹](native_motion.json) |
| Ubuntu 内部 ROS 2 与固件模型 | 4/4 成功，每次 46 个模拟控制包。各轮最大包间隔 22.065～26.877 ms，最大跟踪误差 0.263～0.266° | [第 1 轮](local-moveit.json) · [第 2 轮](local-moveit-2.json) · [第 3 轮](local-moveit-3.json) · [第 4 轮](local-moveit-4.json) |
| ROS 2 单轴及取消 | 反序关节名还原正确。模拟 J1 目标 1°，结束 0.9991°。另一次中途取消，停止并确认空闲 | [单轴](local-success.json) · [取消](local-cancel.json) |
| 故意延迟 175 ms | 超过 120 ms 的确认期限。第 5 个指令后停止，丢弃迟到的第 5 个确认，ROS 返回 ABORTED，没有重发 | [Ubuntu](local-stall.json) · [跨系统](verified-stall.json) |
| Windows 与虚拟机经 SSH | 六轴测试一次通过，重复时第 16 个包后发生自然超时，按保护逻辑终止。该次标为未通过，保留记录 | [成功](simulation-moveit.json) · [超时](verified-moveit.json) |
| 只预览 | 另一个 ROS 进程提交轨迹，输出与规范化目标完全一致。返回未执行，无伪成功 | [预览结果](preview.log) |
| 自动化测试 | 69 项通过，覆盖身份、目录、K230 报文对照、序号回绕、过期、异常退出、失联、取消、末态及真实记录拦截 | [测试日志](tests.txt) · [测试代码](test_native.py) |

**测量边界**　[固件模型](model.cpp)直接编译当前主控的 [stream_controller.cpp](../../K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/stream_controller.cpp)。模型每 5 ms 更新控制器，按有限滞后生成反馈。USB 设备响应、驱动器、惯量、负载和碰撞没有用实物复现。报告中的模拟误差、间隔和停止结果不能替代真机验收。Ubuntu 内部测试仍运行在 VirtualBox 中，没有验证原生 Linux 硬件时序。

## 代码与保护

| 文件 | 职责 |
|---|---|
| [ref_native.py](../src/dummy_driver/dummy_driver/ref_native.py) | 枚举、目录与设备双重身份核对，按端点限制读写，校验 ACK、长度和序号。拒绝使能、重启、校准、配置保存等命令 |
| [ref_motion.py](../src/dummy_driver/dummy_driver/ref_motion.py) | 使用单调时钟插值，按状态确认推进，检测调度中断、路径偏差、跟踪故障和稳定到位 |
| [ref_action.py](../src/dummy_driver/dummy_driver/ref_action.py) | ROS 2 FollowJointTrajectory，映射六轴顺序、单位、反馈、取消和结果。使用[Humble 动作定义](https://raw.githubusercontent.com/ros-controls/control_msgs/humble/control_msgs/action/FollowJointTrajectory.action)的路径与目标容差字段 |
| [host.py](host.py) | 本机单次会话、预览文件比对、主机与 ROS 进程通信、超时处置及结果记录 |
| [twin.py](twin.py) | 离线 C++ 固件模型和模拟 Fibre 报文，不打开 USB |
| [plan_fixture.py](plan_fixture.py) | 仅向隔离的 MoveIt 请求 plan_only 轨迹，不向执行控制器发送该轨迹 |

调试版按单轴相对起点最大 3°、速度 5°/s、加速度 20°/s²、最长 20 秒限制请求。入口需有外部确认的已使能状态，连续 3 帧稳定、均到位，起点误差不超过 0.1°，使用当前机器零补偿为全零的坐标约定。若标定更改，需要重新核对。固件边缘软限位采用实际起点，超限直接拒绝。每条目标以位置线性插值，速度前馈为零。请求中附带的速度、加速度仅用于上界检查，不重建样条。

发送节拍目标 20 ms。单帧的回包年龄加本地 USB 往返须小于 25 ms。主机每次只等待一条对应的确认，120 ms 内未按时确认不再送目标。流式控制器看门狗设为 250 ms。异常后不补发历史目标、不自动重连或使能。停止只请求结束流式控制并确认空闲，电机失能与物理急停是独立操作。若通信已断，软件不能保证实际停止。连续三次实测到位且退出后复核通过才报告成功。

## 复现

已同步至虚拟机独立目录 `~/dummy_ros2_1230`。原 `~/ros2_ws` 未改。虚拟机 USB 自动捕获保持关闭。以下命令只运行模拟设备，均不操作机械臂。

在 Ubuntu 终端使用同机模式，优先复测这条路径。

~~~bash
cd ~/dummy_ros2_1230
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=72 OPENBLAS_NUM_THREADS=1
cd native_ref
python3 -B check_preview.py
python3 -B host.py --simulate --ros-local --demo moveit
python3 -B host.py --simulate --ros-local --demo cancel
python3 -B host.py --simulate --ros-local --demo stall
~~~

在 Windows 工程根目录运行自动化测试。首轮模拟需要本机 g++，主机测试不需要打开虚拟机。跨系统模拟需要启动 SwitchPi_dummy。

~~~powershell
python -B -m pytest -q -p no:cacheprovider ros2_ws/native_ref/test_native.py ros2_ws/src/dummy_driver/test
python -B ros2_ws/native_ref/host.py --simulate --demo moveit
~~~

若需单独核对已连接的真实主控，先退出占用 REF 的其他程序，在 Windows 执行 `python -B ros2_ws/native_ref/host.py --inspect`。该模式仅允许协议目录、设备身份、状态及计数的读取。

模拟、预览、实机三个 action 前缀分别为 /dummy_ref_sim、/dummy_ref_preview、/dummy_arm_controller，后缀为 /follow_joint_trajectory。默认无执行权限。实机入口还要求本机交互确认和逐点匹配已审核的轨迹文件。没有将可写入口接入默认启动或旧工作台。测试轨迹只在模拟场景规划，未包含现场桌面、托架及线缆，不能直接用作实机审核文件。

## 下一步的边界

先解决实际起点、独立使能手段、现场防护与直连时序，再做单轴实物验收。不能通过放宽延迟阈值、伪造到位或填入目标角绕过条件。双相机图传和夹爪的独立授权仍是后续任务。
