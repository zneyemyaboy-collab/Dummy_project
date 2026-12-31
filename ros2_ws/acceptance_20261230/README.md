# Dummy ROS 2 · AGY 执行与独立验收

**双相机离线回放通过。控制改动仅通过模拟功能验收，未通过实机放行评估。** 默认控制逻辑保持原状。未接管 USB，未向实体机械臂发送指令。夹爪、28D 电机及其固件、接线和采购均暂停，待实物到货后另行处理。

## 任务分工

本轮通过本机 Antigravity CLI 1.6.5 的独立任务副本执行。Gemini Neon High 实现两项功能，Gemini Neon Low 修复取消竞态并分析历史时延。Codex 负责选取输入、核查差异、独立测试、退回修复、合入及验收判定。AGY 只接触了必要源码和任务要求，没有拿到设备接口、相机图像或 SSH 凭据。[执行会话记录](agy_sessions.json)

## 一、Windows 定时执行与 ROS 监督

[实现](../native_ref/paced.py)使用本地 20 ms 目标周期，ROS 回传以约 40 ms 为目标合并反馈，最多一条确认在途和一个待发样本。首帧需确认后才进入模拟运动。120 ms 确认超时、25 ms 反馈时效和 250 ms 固件看门狗保持原值。仅在 [host.py](../native_ref/host.py) 中显式选择 --simulate --paced 才启用。实机、预览、只读检查三种入口均拒绝 --paced。

**发现并复核的缺陷**　初稿在工作线程已收到取消后，下一轮可能先发一个模拟目标，再检查取消。独立用例复现了 1 次额外发送。退回 AGY 后，在流式触发和每次提交前检查已经锁存的状态。复验取消、断线、错序及布尔类型冒充序号均没有在已观察到异常后继续发包。确认传输仍需时间，不能将这个结果理解为零延迟制动。[独立测试](check_pacing.py) · [故障注入与延迟对照](independent_timing.json)

| 相同 MoveIt 轨迹 | 原版最大指令间隔 | 新版最大指令间隔 |
|---|---:|---:|
| 固定注入 35 ms 回复延迟，单次模拟 | 41.729 ms | 26.253 ms |
| SSH 第 1 轮 | [22.492 ms](baseline.json) | [21.564 ms](ssh-moveit.json) |
| SSH 第 2 轮 | [22.134 ms](ssh-sync-2.json) | [29.262 ms](ssh-paced-2.json) |
| SSH 第 3 轮 | [24.768 ms](ssh-sync-3.json) | [32.126 ms](ssh-paced-3.json) |
| SSH 第 4 轮 | [23.308 ms](ssh-sync-4.json) | [44.105 ms](ssh-paced-4.json) |

SSH 测试用真实 Windows 与本机 VirtualBox 中的 ROS 2 Humble，通过 C++ 固件模型执行，没有连接物理电机。四轮新旧版本都返回成功。新版在固定延迟下改善明显，但 SSH 四轮中三轮最大间隔更大。样本不足以证明长期性能优劣，不能将新版作为实机默认值。

Ubuntu 内部同进程组另做四轮，第一次[确认静默 121.772 ms 后停止](local-moveit.json)，随后[第 2 轮](local-moveit-2.json)、[第 3 轮](local-moveit-3.json)、[第 4 轮](local-moveit-4.json)均成功。发生在虚拟机内部的超时说明不能只归因于 SSH，未定位操作系统级根因。[跨系统取消](ssh-cancel.json) 和 [175 ms 延迟注入](ssh-stall.json) 均确认退出流式模式。合并反馈期间允许继续运行已审核轨迹，直到取消生效或监督超时，这个风险是暂不放行的原因之一。

[历史时间记录复算](audit_timing.json)中，虚拟机直通 2394 帧有 14 个主控时间间隔超过 120 ms，最长 207.989 ms。Windows 直连的 1106 帧没有超过 120 ms 的间隔，最长 82.011 ms。两批时长不同，仅作为复核材料。

## 二、双相机配对和 ROS 2 回放

- [相机使用说明](../src/dummy_driver/CAMERA.md) · [配对代码](../src/dummy_driver/dummy_driver/camera_pair.py) · [回放节点](../src/dummy_driver/dummy_driver/camera_replay.py)
- 用 [35 秒实测时间记录](../../K230_Dummy_USB/build/dual_timing/20261227-064403-both.json)中的 1051 条俯视与 522 条腕部记录，按同一电脑的收齐帧时间排序。30 ms 门限下得到 519 个不重复帧对，俯视剩余 532 条、腕部剩余 3 条。时间差中位数 10.245 ms，P95 17.953 ms，最大 20.836 ms。[统计](camera_summary.json) · [逐对帧号](camera_pairs.json)
- 另取前 180 条时间记录，重复使用两张本地 JPEG 样帧做消息传输测试。独立 ROS 订阅端收齐 120 张俯视、60 张腕部和 58 对元数据。逐张核对字节内容、序号、相对时间及帧对时间差。这仅验证离线软件配对和消息链路，未验证两台相机同时曝光、图像实时传输或硬件同步。[订阅记录](cam-check.log) · [时间核对](independent.json)
- 三个话题均在 /dummy_replay 下，验证期间无实机 /joint_states 发布者。没有触碰在线相机服务。

## 三、复现入口

Windows 在项目根目录运行以下离线检查，依赖已有 Python 及 g++。不要附加任何实机参数。

~~~powershell
python -B -m pytest -p no:cacheprovider -q ros2_ws/native_ref ros2_ws/src/dummy_driver/test
python -B Dummy_Direct/test_offline.py
python -B ros2_ws/acceptance_20261230/check_pacing.py
python -B ros2_ws/acceptance_20261230/check_cameras.py
~~~

本轮 [130 项测试与 13 个子测试](suite.txt) 通过，另有 [11 项 REF 只读回归](ref.txt) 通过。模拟时延指标会随负载变化。启动 SwitchPi_dummy 后可在虚拟机内复现，保持 USB 自动捕获关闭。

~~~bash
cd ~/dummy_ros2_1230
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=72 OPENBLAS_NUM_THREADS=1
python3 -B native_ref/host.py --simulate --paced --ros-local --demo moveit
python3 -B native_ref/host.py --simulate --paced --ros-local --demo stall
python3 -B accept_agt/verifycam.py "$PWD/accept_agt/video_verify.jsonl"
~~~

验收结论只适用于本轮离线构建。下一轮应分开记录 Windows 调度、虚拟机调度、消息确认和 USB 读取四段延迟，再考虑在独立保护下做实机评审。
