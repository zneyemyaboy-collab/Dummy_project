# Dummy · ROS 2 双相机实拍和控制时序验收

> 本页保留旧版收包配对记录。当前 ROS 入口和验收结果见[发送时刻配对复测](../latency_20261230/README.md)。

**只读图传与接收时间对齐通过短测。** 暂不把这批帧对当作同步曝光训练数据。控制节拍优化保持模拟专用。AGY Gemini Neon High 完成开发，Neon Low 执行接口修复和启动器开发，Codex 负责独立验收。[执行会话](agy_sessions.json)

## 实机数据到 ROS 2

Windows 读取两块 K230 和 REF，经过已有的本机 SSH 连接送至 SwitchPi_dummy 内的 ROS 2 Humble。全程只读机械臂，开始时电机已使能，主控静止，未发运动、使能、失能或夹爪命令。实拍图像只在本机内存与本机虚拟机之间传递，验收记录只保存时间、角度、统计和帧号。没有把画面交给 AGY。

| 15 秒实拍 | Windows 采集 | ROS 发布 | 独立订阅 |
|---|---:|---:|---:|
| 俯视 JPEG | 452 | 452 | 452 |
| 腕部 JPEG | 135 | 135 | 135 |
| 关节快照 | 450 | 仅用于插值 | 不向运动话题发布 |
| 双视角配对 | — | 125 | 125 |

[发送及发布日志](runtime.txt) · [独立订阅结果](live_out.txt) · [时间和角度记录](live_out.json) · [检查脚本](verify_metadata.py)

每个帧对用两幅图像在电脑收齐的时间中点匹配前后两帧关节角。124 对有有效角度，首对缺少更早的关节读数，保持空值。所有记录 execution_allowed 均为 false。复核了每一对对应的两条图像时间戳，另抽样解码 31 张俯视和 9 张腕部图像，没有解码失败。数据说明本轮传输无额外缺帧，不代表传感器、无线传输或取最新帧的过程没有丢帧。

**时序限制。** 125 对的接收时差中位数 9.26 ms，P95 为 16.64 ms。换用映射到主机时钟的板端发送时间，中位差为 57.26 ms，90 对超过 30 ms。腕部有 9 次收帧间隔超过 200 ms，最长 1.269 秒。发送时间也不等于曝光时间。实机保持静止，动态跟踪的时间精度未验证。[时间口径复算](capture_timing.json)

## 独立交叉检查

- [Windows 单独实拍](windows_camera_audit.json)用时 12 秒，360 帧俯视、164 帧腕部、357 个关节样本。160 对中 154 对插值结果逐条重算一致，4 对缺少连续关节样本，首尾各 1 对无完整包围样本。
- 初次历史回放时订阅者尚未完成发现，仅收到 126 帧。等待订阅端就绪后，[复测](known-sub.txt)收齐 180 帧和 58 对记录。使用历史时间戳、重复样帧和已知线性关节序列，58 对插值最大偏差小于 10⁻⁶°。这只检验算法。
- AGY 返修了预检不看时效、关节年龄发送类型不一致、启动器超时过短等问题。持续无新鲜关节反馈、运动状态变化、明显姿态漂移均会停止采集。过期数据被丢弃并留下序号缺口，接收器不跨缺口插值。

## 控制节拍对照

同一 MoveIt 轨迹经 Windows 和本机虚拟机 SSH 送到 C++ 固件模型。新版用条件变量按新样本和确认事件唤醒，模拟报告新增 timing_trace，记录各控制步、应答与异常发生时间。实际机械臂没有接收这些轨迹。

| 轮次 | 原同步方式最大间隔 | 新版模拟最大间隔 |
|---|---:|---:|
| 1 | [34.021 ms](sync1.json) | [21.558 ms](paced1.json) |
| 2 | [22.920 ms](sync2.json) | [25.044 ms](paced2.json) |
| 3 | [22.743 ms](sync3.json) | [22.026 ms](paced3.json) |

六轮均通过。新版第二轮较慢，不足以证明在任意负载下都更稳。[取消](cancel.json)和[超时](stall.json)均正常停发并确认模拟控制器退出。模拟中的 USB RTT 衡量模型调用耗时，不是实机 USB 延迟。现有 25 ms、120 ms 和看门狗检查保留。真实运动仍不使用 --paced。

[175 项测试与 47 个子测试](tests.txt) · [11 项 REF 回归](ref.txt) · [独立故障注入](independent_timing.json)

## 复验入口

[Windows 启动器](../native_ref/live_bridge.py) · [只读采集器](../native_ref/live_feed.py) · [ROS 接收节点](../src/dummy_driver/dummy_driver/camera_live.py) · [插值模块](../src/dummy_driver/dummy_driver/fusion.py) · [模拟节拍](../native_ref/paced.py)

本轮双核 Ubuntu 启动时内核报告任务阻塞，正常关机流程未完成，按此前授权仅强制重启该虚拟机，临时改为单核。之后编译和验收成功。未证明 CPU 数量是根因。结束时已停止采集，确认腕部和俯视图传释放，虚拟机正常关机并恢复双核。USB 自动捕获保持关闭，设备保留在 Windows。虚拟机工作区为 ~/dummy_ros2_1230。

先启动虚拟机。Ubuntu 终端执行以下命令，并先让查看器订阅图像话题。

~~~bash
cd ~/dummy_ros2_1230
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1
ros2 topic hz /dummy_observe/camera_pairs
~~~

两路图像话题为 /dummy_observe/cam_top/image_raw/compressed 和 /dummy_observe/cam_wrist/image_raw/compressed。Windows 工程根目录运行以下命令。第一条只检查入口，第二条显式打开相机，默认只接受失能且静止的机械臂。

~~~powershell
python -B ros2_ws/native_ref/live_bridge.py
python -B ros2_ws/native_ref/live_bridge.py --live --seconds 15
~~~

如机械臂已使能，须先确认现场静止、六轴到位、无人同时操作，才可额外指定 --observe-stationary-enabled。此参数不改变电机使能状态。不要和现有工作台、其他 USB 读取程序同时占用设备。夹爪及 28D 继续暂停。
