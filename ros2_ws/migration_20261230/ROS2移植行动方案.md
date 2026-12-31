# Dummy V2 移植到 ROS 2 的行动方案

> 本文是改线前的设计方案。后续已确认 REF 直连并做过实机只读验收。当前接线、修正项和运行步骤见[直连验收与启动](直连验收与启动.md)。

**先让 RViz 显示实测姿态，让 MoveIt 只做规划。再把六轴控制从腕部 K230 迁到电脑。** 保留现有双相机、舵机夹爪和 STM32 主控固件。首阶段不用买硬件、拔线或重刷。成功的第一步是能在虚拟模型中回放今天的 193 帧使能数据，并证明任何模拟动作都不会访问实机。

## 1　电脑现在接到了什么

2026 年 12 月 30 日 13:54（北京时间），Windows 枚举到 11 个 USB 设备节点和 14 个复合设备子接口，均报告 OK。计数不含根集线器，复合设备的 A、B 通道共用同一枚芯片。[完整 USB 快照](USB设备快照.csv)记录了系统实例和端口。[工程设备表](../../K230_Dummy_USB/tools/imitation/config.py)用于按序列号认板。以下路径从同一 USB 根控制器开始，数字为沿途端口号。

| 设备与路径 | 身份 | 现有功能 | 迁移时怎么处理 |
|---|---|---|---|
| 腕部 K230，2 → 3 | CH342，1A86:55D2，序列号 5C38089142 | COM9 控制台，COM11 为 B 通道，连接板端 Python 控制接口 | 在最终直连前，六轴反馈、夹爪操作和腕部图传的启动共享 COM11，统一交给一个进程 |
| 俯视 K230，2 → 4 → 2 | CH342，1A86:55D2，序列号 5C78108979 | COM10 控制台，COM12 是同板 B 通道，现配置空闲 | 不将 COM12 认成机械臂，也不在采图故障时自动重启板子 |
| 俯视 K230 的第二条连接，2 → 4 → 3 | CanMV，1209:ABD1 | COM15 与文件传输接口，现有程序经 COM15 取 JPEG | 保留独立取图。它与上一行对应同一块板，不能按第三块 K230 计 |
| ST-LINK，2 → 4 → 4 → 1 | 0483:3748 | 主控烧录、调试 | 留在宿主机，不当作 ROS 控制接口 |
| HD Camera，7 | 3196:0244，USB 视频设备 | 独立枚举，物理机位未核实 | 不自动绑定为腕部或俯视相机 |
| 其他设备 | 3 个 USB Hub、KB87 接收器、游戏鼠标、Intel 蓝牙 | 与本次控制链无直接关系 | 不整体透传集线器 |

没有枚举到预期的 REF 运行接口 **1209:0D32**，也没看到项目登记的 102-LD 主动臂 CH340（1A86:7523）。现有工作台仍在运行。本轮只做枚举、文件检查和方案设计，没有接管串口、启动相机、改变虚拟机或给机械臂发指令。此前的使能自检是历史样本，不能据此推断此刻的电机状态。

~~~text
当前接线
电脑 ── COM11 ── 腕部 K230 ── USB Fibre ── REF ── CAN ── J1…J6
                   ├── I²C ── PCA9685 ── 舵机夹爪
                   └── Wi-Fi TCP ── 电脑接收腕部图像
电脑 ── COM15 ── 俯视 K230

目标接线
电脑 ROS 2 ── 独占 REF 的 USB 数据接口 ── REF 保留 200 Hz 控制与保护 ── 六轴
          ├── 腕部 K230 ── 相机和独立授权的夹爪
          └── 俯视 K230 ── 相机
~~~

最终由电脑做轨迹规划和任务调度，REF 负责本地执行。图像消费者按需订阅，停掉图像显示不影响六轴通信。现有 USB 设备集中在同一上游端口 2，后续若出现丢帧，再用独立根端口做对照。现有拓扑本身不能证明带宽已饱和。

## 2　接入真机前先处理五个问题

| 优先项 | 工程中已经核实的情况 | 要做的修改与通过条件 |
|---|---|---|
| 命名姿态 | [旧 SRDF](../src/dummy_moveit_config/config/dummy_v2_k230.srdf) 的预览 resting 为 J2 −64.61°、J3 80.51°。[主控 Resting](../../K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.h) 为 −75°、180°，J3 相差 **99.49°**。旧 home 的 J3 为 107.5°，[主控 Homing](../../K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.cpp) 为 90° | 旧观察位改独立名称，旧 resting 不准用于执行。用弧度建立命名位姿对照测试，校验模型和语义文件的机器人名称。失能下垂原样显示并告警 |
| 首帧与速度 | [旧轨迹桥](../src/dummy_driver/dummy_driver/trajectory_bridge.py) 的 1° 内缩会把真实 Resting 改成 −74°、179°。起点容差 15°。[规划器](../src/dummy_moveit_config/config/joint_limits.yaml) 上限约 30°/s、120°/s²，桥默认 20°/s、80°/s² | 起点按实测校验，不悄悄移动到另一个起点。从限位边缘出发与从中间返回边缘分开验证。按全链条较低上限重新计时，保留主控软限位，不能满足就拒绝 |
| 串口与授权 | [旧连接器](../src/dummy_driver/dummy_driver/board.py) 打开时发送中断字符。轨迹、[夹爪节点](../src/dummy_driver/dummy_driver/gripper_node.py) 在真机准备阶段均有解锁和整臂使能调用。旧夹爪状态查询即使 dry_run 也可碰串口 | 只有一个进程管理串口。只读、规划和执行三种启动方式隔离，默认不加载写接口。禁止启动、重连、夹爪或接收轨迹时自动使能。模拟测试中串口打开次数为零 |
| 反馈与成功判定 | 旧桥把目标值复制给动作反馈 actual，结束后固定等 2 秒就报告成功。[今天的实测](../../K230_Dummy_USB/build/can_idle_fix_20261228/deploy-20261230-1316/rest-commission-1334/使能自检.md)中出现全部到位标志后 J6 仍在变化 | actual 只用实测，未测速度不填假零。按路径误差、末端容差、连续稳定时间和反馈时效验收。过期、拒帧、取消、超时分别报告，不得误报成功。[动作定义](https://raw.githubusercontent.com/ros-controls/control_msgs/jazzy/control_msgs/action/FollowJointTrajectory.action) |
| USB 直连与夹爪 | [旧直连观察程序](../../Dummy_Direct/ref_observe.py) 只接受 352 端点、23,512 字节、CRC 0xA514。现用 [stream_power_rgb](../../K230_Dummy_USB/canmv/dummy_interface.py) 为 **353 端点、23,574 字节、CRC 0x4C7E**。[夹爪写入](../../K230_Dummy_USB/canmv/local_gripper.py) 依赖腕部控制器 READY | 先在离线测试中核验新目录、读请求校验字和输出白名单。REF 挪到电脑后腕部控制器将失去原 USB 从设备，先设计独立夹爪授权与故障保护。切换前保留现有运行方式 |

## 3　环境选择

**在这台电脑上先复用 Humble 做离线验证。** Windows 11、i9-13900H、系统可用物理内存总量约 15.7 GiB，检查时空闲约 1.5 GiB。已安装 VirtualBox 7.1.18，WSL 报告未安装，当前 Windows 命令路径未发现 ros2、colcon、rviz2。现有 [ROS 工作区](../README.md) 记载 Ubuntu 22.04 / ROS 2 Humble 曾完成 MoveIt 与真机试动。当前没有启动虚拟机验证该环境。

- VirtualBox 注册指向桌面下的“虚拟机环境”，该路径已失效。[现存配置](../../虚拟机环境/SwitchPi_dummy/SwitchPi_dummy/SwitchPi_dummy.vbox)在 Dummy project 下，活动配置为 2 核、2 GiB，两个基础磁盘和三个快照磁盘文件都在。先备份配置、核对磁盘与快照父子关系，保留原快照，修复注册路径。文件存在不能说明可启动。
- 第一次启动前关闭两条自动 USB 捕获规则。旧 CH342 规则没有序列号，可能同时匹配两块板，另一条匹配 ST-LINK。先腾出内存，只启动无硬件的最小环境。保留宿主机工作台，避免把同一串口交给两个系统。[VirtualBox 7.1 USB 过滤规则](https://docs.oracle.com/en/virtualization/virtualbox/7.1/user/EN-VBOX-7-1-USER.pdf#page=95)
- **长期真机方案优先原生 Ubuntu 24.04 + ROS 2 Jazzy + MoveIt 2**。这是 [MoveIt 官方推荐组合](https://moveit.picknik.ai/main/doc/tutorials/getting_started/getting_started.html)。旧工程记录过虚拟机卡顿 5～10 秒，远超旧桥 300 ms 流式看门狗。若旧环境恢复成本高，直接转新环境，避免同时维护两条执行链。现阶段不改系统或分区。

## 4　按这个顺序实施

下表是后续工作和建议验收条件。本轮没有安装或运行 ROS 2。

| 阶段 | 行动 | 通过条件 |
|---|---|---|
| ① 离线恢复 | 核对虚拟机，重新构建 dummy_description、dummy_driver、dummy_moveit_config。复用 [V2B 模型](../src/dummy_description/urdf/dummy_v2b_k230.urdf)，本次静态检查 6 个转动关节、7 个固定关节、47 个网格引用均存在。先校正命名姿态，再用[实测轨迹](../../K230_Dummy_USB/build/can_idle_fix_20261228/deploy-20261230-1316/rest-commission-1334/response.json)回放 | RViz 正确显示 j1～j6，角度只转换一次。按主控时间戳回放 193 帧，核对 J2、J3 回到 −75°、180° 和 J6 的滞后。另用[保持复核](../../K230_Dummy_USB/build/can_idle_fix_20261228/deploy-20261230-1316/rest-hold-213722/feedback.json)核对终态。假状态、回放和实机不同时发布 |
| ② 现有接线下的只读联调 | Windows 工作台继续独占 COM11。优先从其已有状态订阅读取关节值，经仅主机可访问的连接送进虚拟机，单独标记来源与接收时刻。若工作台只提供低速或舍入值，就只做显示，不能用来控制 | 无命令回传通路，工作台不掉线；模型与界面一致，断开后显示过期，不用重复旧值填充。虚拟机或 RViz 退出不影响原控制链 |
| ③ 真机反馈与规划 | 在安排好的交接窗口将串口交给唯一的采集进程。按序列号和通道解析端口，使用已运行的腕部控制器与 [read_state](../../K230_Dummy_USB/canmv/dummy_stream.py)，不打断 REPL、不重启控制器。先发布诊断，校验通过再供 MoveIt 读取。把桌面、托架、夹爪和腕部相机加入碰撞场景 | 记录至少 60 秒的发布频率、PC 往返耗时、六轴最旧反馈年龄、时钟回绕及故障码。保留 25 ms 主控反馈保护。分别报告 CAN 时效和 PC 数据总延迟。规划时不注册真机执行服务，不能将越限读数裁剪成合法起点 |
| ④ 电脑直连 REF | 先离线更新 [只读工具](../../Dummy_Direct/ref_observe.py) 和测试。待整臂按现场规程停稳、可靠承重、失能并隔离动力后，才安排把原来连到腕部 K230 的 REF **数据口**交给电脑。检查供电与 USB 接口后再接线，保留 ST-LINK 作为调试口。切换阶段不依赖腕部原夹爪功能 | 只认唯一 1209:0D32，枚举并核对接口 2、Bulk OUT 0x03、IN 0x83。校验 353 端点、CRC、描述和设备身份，随后只读端点 343 的 30 字节状态。动力隔离时无驱动回包不能判为通过，等现场确认驱动通信条件再做失能反馈测试 |
| ⑤ 低速执行 | 上线单一执行器，沿用 MoveIt 动作接口。先用假设备测超时、取消、拒帧、掉线和重连，再在现场单独确认动作范围、急停、承重和碰撞净空，先单轴小幅往返、再六轴空载 | 无自动使能或重放；控制来源消失时停止发新目标，按主控保护减速并报告。用实测关节误差判断成功。验证运动后才开放抓取，禁止用持续补发旧目标掩盖上层掉线 |
| ⑥ 双相机、夹爪与抓取 | 相机只读接入可与③并行。沿用俯视 USB 和腕部 Wi-Fi，单独验证腕部脱离 REF 后的采集与夹爪授权。再校准抓取中心、手眼关系和桌面高度，补齐[旧抓取节点](../src/dummy_driver/dummy_driver/grasp_node.py)到悬停位这一段的碰撞检测 | 分别统计两路帧率、丢帧、配对时间差及延迟分位数。空夹爪开合不触发六轴使能；无位置反馈时仅报告指令结果。先做无物演练，再做重复抓取，最后接入示教和 ACT |

### 接口约定

- **状态**　统一按 j1～j6 排列，发布 /joint_states，单位 rad。额外在 /dummy/diagnostics 报告身份、时钟、反馈年龄、使能位和故障状态。初次观察和日志回放使用独立命名空间。未测出的速度或力矩留空。[JointState 定义](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/JointState.msg)
- **执行**　保持 /dummy_arm_controller/follow_joint_trajectory，先复用现有控制器配置。待直连时延和故障处理验证完成，再决定是否改用 ros2_control，避免两套执行器同时接管硬件。[MoveIt 控制器接口](https://moveit.picknik.ai/main/doc/examples/controller_configuration/controller_configuration_tutorial.html)
- **图像**　建议使用 /cam_top/image_raw/compressed、/cam_wrist/image_raw/compressed，并分别配套 camera_info。腕部光学坐标系在当前模型中挂于 wrist_before_j6，不能直接假设随 J6 转动。现有板端时间戳是发送时刻，须与曝光时间区分，缺测时保留时间来源和误差估计。[图像消息时间语义](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/CompressedImage.msg)
- **夹爪**　保留 /gripper/open、/gripper/close、/gripper/status，先移除隐式使能，现阶段沿用 PCA9685。新 28D 夹爪单独验证，不把它当作已接入的第七轴。
- **版本及性能基线**　[旧工程实测](../README.md)中串口桥约 12 Hz，20 Hz 曾严重滞后。今天 1～4 ms 的使能回包是主控看到的反馈年龄，不能换算为 ROS 控制频率。[历史双相机测试](../../K230_Dummy_USB/build/dual_timing/双相机实测.md)显示腕部传输偶有超过 200 ms 的延迟，迁移后须同条件复测。若后续改为两块 CanMV 均走 USB，先解决同 VID/PID 的稳定区分。

### 失败时如何退回

遇到身份不符、状态过期、反馈与目标混淆或碰撞检查失败，停止升级到下一阶段。保留旧工作台、腕部模块与[已验收的 REF 版本](../../K230_Dummy_USB/build/can_idle_fix_20261228/deploy-20261230-1316/刷写验收.md)。没有改过线时先释放 ROS 采集进程的端口，再恢复原工作台。已切换数据线时，先按现场停机规程安全隔离，再恢复 REF 到腕部 K230 的原接线，核对协议、失能和零点后再交还。任何回退均不自动恢复运动。
