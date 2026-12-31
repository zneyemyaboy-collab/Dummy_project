# Dummy Direct　电脑直连与舵机夹爪接入评估

[最新直连验收与启动](../ros2_ws/migration_20261230/直连验收与启动.md) · 下文硬件设计为前期评估。

范围为黑红 Dummy-B V2 六轴从臂与现用四连杆舵机夹爪。依据本机保存的任同学版 PCB、视频款 STEP、当前 REF 源码及 2026-12-27 的历史回读。未核实实物各轴板号、实际焊接、电源容量及当前驱动固件。本目录没有执行运动的程序，未改原 ROS 工作区或底层固件。

## 控制分工

~~~text
电脑 Ubuntu + ROS 2 / MoveIt 2
      │ 一条 USB 数据线，原生 Fibre Bulk
      ▼
REF STM32F405RGT6　保留 200 Hz 控制与本地超时保护
      ├── CAN1 ── J1 … J6 各自的闭环步进驱动
      └── CAN1 ── 夹爪接口（候选节点 7）── 50 Hz PWM ── 现有舵机
                                              ↑
                                       独立、受保护的舵机供电
~~~

K230 可退出机械臂控制。倘若仍用原双相机，板端只负责采图；彻底拆除板卡还需替换图传、相机标定与相机支架。上面的一根 USB 仅指机械臂控制通信。供电和相机另计。

电脑负责规划、视觉、任务与人机交互。REF 继续处理 200 Hz 控制、流式限速与看门狗，各关节电机板继续运行 20 kHz 电机环。电脑程序不得以维持主机心跳的形式掩盖上层控制者离线。掉线后不回放旧指令，夹爪状态未知时不擅自松爪。

## 轴、板与接口

| 轴 | CAD 电机 | 设计驱动板 | 传动 |
|---|---|---|---|
| J1 | 42-34 | Motor-42 | MiniF-11，50∶1 |
| J2 | 42-40 | Motor-42 | 同步带及 MiniF-11，50∶1 |
| J3 | 42-34 | Motor-42 | 同步带及 MiniF-11，50∶1 |
| J4 | 35-28 | Motor-35 | MiniF-11，50∶1 |
| J5 | 35-20 | Motor-35 | 同步带及 Mini8，50∶1 |
| J6 | 35-20 | Motor-35 | 直驱，1∶1 |

[Motor-35 PCB](../1.Dummy%20V2任同学整理/1.Dummy%20V2任同学整理/1.Hardware/motor35/PCB源文件/Motor-35.PcbDoc) 和 [Motor-42 PCB](../1.Dummy%20V2任同学整理/1.Dummy%20V2任同学整理/1.Hardware/motor42/PCB源文件/Motor-42.PcbDoc) 都有 U3 STM32F103CBT6、U1/U2 两颗 TB67H450FNG 分别驱动两相、U8 MT6816 输入轴磁编码器、U5 SN65HVD232D、U6 ME3116、U7 LP2992。两版电容、采样和布置有差异。R1 为另一个设计版本，未假定上机。

电机板 P1 与 P2 贯通母线电源和 CAN。P3 是 SWD 和 UART 的调试口，5、6 脚分别接 PB6、PB7。底座 REF 的 P2、P3 与电机板同名接口功能不同。端子序号按板上焊盘，不能靠线色或插头朝向推断。两个驱动板的 S1 有三位 ID 和一条通过 R12 的 120 Ω 支路。新增节点要核对实际拓扑和终端，不能逐板叠加终端。

## 夹爪方案取舍

| 方案 | 改动 | 约束 |
|---|---|---|
| 首选成套方案，保留灯环及六块驱动板 | 腕部固定侧增加小型 CAN→PWM 节点，替代 PCA9685。复用总线传输，缩短 PWM 线 | 独立舵机电源、过流和故障处置必须验证。节点使用前先修订 REF 回包分流 |
| 最省板件的候选 | 底座 REF 调试口 P2 的 5 脚是 PA9，可评估改成 TIM1_CH2 输出，经信号调理到腕部 | 当前初始化为 USART1_TX。须核实调试器、启动时序、复用、线束干扰与掉电电平。未经改固件与台架验证不能直连 |
| 只集中改 J6 且利用现有 PCA9685 | 评估把 Motor-35 P3 的 PB6、PB7 从 USART1 改为 I²C1，由 J6 接收专用 CAN 指令、非阻塞驱动原板 | 不可阻塞 20 kHz 闭环或与调试串口并用。须改 J6 固件、验证电平及总线恢复 |
| 最快做独立台架 | 单独的 USB 舵机控制器，或 USB-I²C 适配器配原 PCA9685 | 两路 USB 控制，原 REF 先只读，另一路独立测试。先验证再考虑集成 |

- [STM32F103 数据手册](https://www.st.com/resource/en/datasheet/stm32f103cb.pdf#page=32) 说明 PB6、PB7 复用 I²C1、TIM4 及重映射 USART1。当前 [Motor-35 应用](../1.Dummy%20V2任同学整理/1.Dummy%20V2任同学整理/2.Firmware/dummy-35motor-fw/UserApp/main.cpp#L93) 已把 TIM4 用作 20 kHz 闭环。不能直接把 TIM4 改成 50 Hz；TIM2 的 PWM 同样服务于两相电流参考。
- [REF PCB](../1.Dummy%20V2任同学整理/1.Dummy%20V2任同学整理/1.Hardware/ref-controller/PCB源文件/REF-Base.PcbDoc) 上 P3-2 连接 U12 的 17 脚 PA3，目前用于 [RGB 的 TIM2_CH4](../K230_Dummy_USB/firmware/dummy-ref-core-fw/Core/Src/tim.c#L537)。P3-1 通过 R27/R29 关联 3.3 V 或 5 V，装配未核实。不能给 6 V 舵机取电。PA9 的复用见 [STM32F405 数据手册](https://www.st.com/resource/en/datasheet/stm32f405rg.pdf)。
- [原夹爪设置](../K230/_Color_Blocks/config.py#L174) 为 PCA9685 地址 0x40、通道 0、50 Hz。历史使用的外部 6 V 供电只作为已有台架基准，优先保留并复测。舵机不从 MCU、USB、逻辑电源或电机原始母线直接取电。若原板退出需重新核对信号参考地或隔离、供电容量、上电默认关断和断线行为。不能用开合命令值冒充开度或夹持力反馈。
- [REF 的 DummyHand](../K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.cpp#L411) 是 CAN 节点 7 的抽象。原命令 0x02 在普通步进驱动器上会触发校准，不得把普通 Motor-35 设置成 7 后就发送开合命令。当前 [CAN 接收](../K230_Dummy_USB/firmware/dummy-ref-core-fw/UserApp/protocols/can_protocol.cpp#L20) 会将 0x23/0x25 的节点号直接作为 motorJ 下标，数组仅含 0～6。先验证帧格式和长度，将节点 7 单独处理，拒绝未知节点，定义版本与设备身份后才可接入反馈。不直接复用旧 GV3 步进夹爪固件。

## 从现有 ROS 2 工程迁移

1. [现有工作区](../ros2_ws/README.md) 曾通过 K230 的 REPL 连接。工作区结构、URDF 和 MoveIt 规划可以复用。虚拟机 SwitchPi_dummy 已修复注册路径，USB 自动捕获已关闭，使用独立工作区运行 ROS 2。
2. 用唯一 USB 所有者读取状态，取代多个节点各自占串口。当前固件为 stream_power_rgb 353 端点，接口 2，0x03 OUT、0x83 IN；描述目录 CRC 0x4C7E。先做只读观测，需关节回包时效和独立零位核验通过。此前 [64 次回读](../K230_Dummy_USB/build/arm_readback/20261227_085830_复核.md) 的最大年龄为 255 ms 饱和值，不能证明具体哪轴异常，也不能直接判定实体驱动损坏。
3. 移植 K230 侧保护，包括独立授权、零点映射、碰撞包络、桌面间隙和故障撤权。保留 REF 本地超时保护。现有 [轨迹桥](../ros2_ws/src/dummy_driver/dummy_driver/trajectory_bridge.py#L31) 和 [夹爪节点](../ros2_ws/src/dummy_driver/dummy_driver/gripper_node.py#L28) 依赖 K230。夹爪预备流程的自动整臂使能已去除，脱离 REF 后的独立授权仍需验证。在旧回位或自动使能逻辑下不安装 D1 肘托。
4. 对外保留六轴 FollowJointTrajectory。夹爪先保留独立开闭服务，具备开度标定、结果判断与反馈后再接 GripperCommand，补可动手指关节、夹爪组与碰撞模型。参考 [MoveIt Humble 控制器配置](https://moveit.picknik.ai/humble/doc/examples/controller_configuration/controller_configuration_tutorial.html)。没有实际反馈时不能宣布到位或抓取成功。
5. 最后再验单轴、六轴、空载夹爪、受控抓取，另做失联、旧目标重放和恢复测试。控制器或 ROS 上报停止不能取代现场独立急停及承重防护。参考 [OSHA 机器人安全技术手册](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)。

## 随附工具

[ref_observe.py](ref_observe.py) 是独立的只读观察程序，不是运动驱动。默认无参数只显示帮助。无自动改 USB 配置、脱离系统驱动、复位、解锁、使能、夹爪操作或自动重连。USB OUT 只发送读取目录和端点 343 状态的请求。程序固定识别当前 23,574 字节协议目录，不接受不同固件。历史状态包由记录的数值重组，不能作为 USB 实测。

在工作区根目录可用 Python 3 和 PyUSB 执行离线测试，硬件访问在测试中被替换为假设备。

~~~text
python -B Dummy_Direct/test_offline.py
~~~

完成实体防护与独立动力隔离，确认主机为唯一连接方后，台架可用 Python 3、PyUSB 和 libusb 读取。参数 --read-usb 显式允许观察，--ros 额外要求已加载 rclpy、sensor_msgs，仅发布 /dummy_direct/raw_joint_states，单位 rad。该话题不应重映射为实机 /joint_states。原始角未重新核验绝对零位。首帧只作计时基准，时钟或反馈异常、使能、故障、角度越限时拒发。新鲜度按主控回包年龄加读回时延小于 25 ms 保守筛选，不能代替完整的安全判断。

实机已验证 Windows REF 原生 USB 只读、ROS 2 观察订阅及 RViz 显示。直连运动和夹爪未测试。独立脚本的 --ros 严格筛选合格样本，watch_ref.py 单独为监测提供带越限标志的反馈，两者均不控制机械臂。
