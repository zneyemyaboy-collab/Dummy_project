# Dummy V2 × CanMV K230 — USB Host Control, Real-Time Teleoperation & ACT Imitation Learning

基于 **CanMV K230 (RT-Smart + CherryUSB Custom Host)** 与 **Dummy V2 六轴机械臂** 的完整具身智能开发仓库，覆盖底层原生 USB Fibre 协议、数字孪生上位机、**Star Arm 102-LD 主动臂 50–60 Hz 流式遥操作**、**双视角 ACT (Action Chunking with Transformers) 模仿学习** 以及 **ROS 2 / MoveIt 2 移植**。

---

## 2026 年 12 月进展入口

| 模块 | 当前进展与入口 |
| --- | --- |
| [Dummy Studio X](DummyStudioX/README.md) | Windows 三维调姿、点位示教、轨迹预演和离线试验台。[电脑与手机同步演示](DummyStudioX/review/手机与电脑同步演示.mp4) · [横屏界面](DummyStudioX/review/手机横屏.png) · [配对与验收](DummyStudioX/review/手机同步与验收.md) |
| [主控和双相机](K230_Dummy_USB/docs/THREE_DEVICE_SLEEP.md) | 三机休眠管理、双 USB 采集、相机标定工具与 REF 固件更新。[现场复核](K230_Dummy_USB/docs/THREE_DEVICE_FIELD_20261227.md) |
| [ROS 2 与 MoveIt 2](ros2_ws/README.md) | [REF 直连与离线驱动验收](ros2_ws/native_ref/README.md) · [图传延迟测量](ros2_ws/bridge_latency_1231/README.md) · [PyBullet 静态检查](rl_sim/README.md) |
| [夹爪设计](gripper_v5c_design/README.md) | [标准轴双短导轨](gripper_v5c_design/standard_shaft/README.md) · [28D CAN 评审](gripper_v5c_design/firmware_review/README.md) · 早期方案 [GV4](gripper_v4_design/README.md)、[GV4S](gripper_v4s_design/README.md)、[GV5](gripper_v5_design/README.md)、[GV5S](gripper_v5s_design/README.md) |
| [停靠架](Dummy_Dock/README.md) 与 [直连接入](Dummy_Direct/README.md) | 空爪支撑、试配图纸和接口评估 |

在 Windows 上运行 [启动 Dummy Studio X 手机同步.cmd](启动%20Dummy%20Studio%20X%20手机同步.cmd)，选择可信局域网中的网卡，开启配对后用手机扫码横屏使用。手机端支持仿真、示教、历史回放和共享只读观测，不向电机发指令。

仓库保留可直接加载的 Studio X 界面、模型和离线仿真库。开发环境、虚拟机磁盘、私有配置、现场原片、编译中间文件与外部资料压缩包留在本机。历史 GV2、GV3 与 Motor-42 改版按原有忽略规则管理，部分 CAD 再生成脚本需要本机 GV3 工具。各版本的接线、限位和标定不可混用，离线验收不能代替实物验证。

## 核心能力与最新进展

1. **K230 原生 USB Host → Dummy V2 完整 Fibre 协议（336 端点）**
   - RT-Smart CherryUSB 自定义 Host 驱动（`K230_Dummy_USB/rt-smart/usbh_dummy_fibre.c`），完整校验 22,501 B descriptor 与 CRC `0xD9E9`。
   - 开机只读探测、双重显式安全门（`I_UNDERSTAND_MOTION` / `I_ACCEPT_MAINTENANCE`）与 300 ms STM32 硬件看门狗。
2. **Star Arm 102-LD 高帧率流式遥操作（`tools/servo/tele_stream.py`）**
   - Windows 1 ms 多媒体定时（`winmm.timeBeginPeriod(1)`）稳定 60 Hz 采集 + 自适应 One-Euro 滤波与 15 ms 外推。
   - 临界阻尼二阶轨迹规划、关节限位软刹车缓冲、小步长精确离桌安全包络（消除近桌 44 mm 假碰撞墙）、PCA9685 夹爪 I2C 总线自愈与 CAN 错峰加速度写入加固（实机 `e95 = 0.30°` 零丢包）。
3. **双视角 ACT 模仿学习全链路（`tools/imitation/`）**
   - **双相机硬件 JPEG 同步拉流**（`cameras.py`）：
     - `cam_top`（俯视全局，独立 K230 USB OTG `COM15` 15 FPS + 自动重连与陈旧帧看门狗）
     - `cam_wrist`（腕部特写，同板 K230 Wi-Fi TCP 10 FPS **全非阻塞 socket + 128 KB 零分配复用缓冲**，与 `tele_stream` 并发运行零看门狗超时）
   - **ACT V1 真机闭环验证**：41 条单视角演示在 AutoDL 云端训练 15 分钟，本地 CPU 推理 `23.6 ms/step`（42 Hz），真机闭环成功率达 ~60–75%。
   - **ACT V2 双视角高精架构**（向后兼容 V1 权重）：
     - 保持 4:3 原比例 `192×256` + `ResNet18 layer3 (stride=16)` → **`12×16 = 192` 空间格/视角**（V1 的 4 倍分辨率，双视角本地 CPU 实测 `44.5 ms/step = 22.5 Hz`）；
     - 标准 **2D (row, col) 正弦空间位置编码**、关闭破坏定位的 `RandomAffine`、采用无批次滞后的 `obs_next (lead=2)` 平滑轨迹目标、夹爪 L1 加权 `1.5×` 与 RAM 预缓存。
4. **ROS 2 / MoveIt 2 数字孪生与抓取闭环（`ros2_ws/`）**
   - 完整 `dummy_description` / `dummy_driver` / `dummy_moveit_config` 三包与 P0 夹爪抓取离线闭环。

---

## 仓库目录规范

### Active Engineering（核心开发目录）

| 目录 | 说明 |
| --- | --- |
| [`K230_Dummy_USB/`](K230_Dummy_USB/) | **主工程**：K230 控制器、PC CLI、数字孪生工作台、流式遥操作、ACT 模仿学习、固件与离线测试 |
| `├─ canmv/` | 上传至 K230 `/sdcard` 的 Fibre 协议栈、安全运动学包络与长期控制器 |
| `├─ workbench/` | Web 3D 数字孪生工作台与 Star Arm 102-LD 主动臂驱动（`leader.py`） |
| `├─ tools/servo/` | 50 Hz 流式遥操作（`tele_stream.py`）、视觉伺服与模式控制 |
| `├─ tools/imitation/` | 双视角录制台（`record.py`）、双相机流（`cameras.py`）、ACT V1/V2 模型/训练/部署 |
| `├─ tests/` | 无硬件依赖的完整单元测试套件与生产源码安全门扫描（`safety_scan.py`） |
| `├─ docs/` | 工程结构、视觉伺服、具身路线与 [模仿学习实战指南](K230_Dummy_USB/docs/IMITATION_LEARNING_GUIDE.md) |
| [`K230/`](K230/) | K230 板端色块视觉与 PCA9685 夹爪底层模块（由上传脚本协同部署） |
| [`ros2_ws/`](ros2_ws/) | ROS 2 + MoveIt 2 驱动、URDF 描述与运动规划工作空间 |

### Reference & Archive（只读参考与历史归档）

| 目录 | 说明 |
| --- | --- |
| `_archive/` | 历史视觉实验、诊断记录与早期提示词归档（只读，不参与运行） |
| `1.Dummy V2任同学整理/`、`稚晖君版本/`、`dummy-auk/`、`dummy-for-classmates-version-master/` | 上游 Dummy Robot / REF 固件与 CAD 参考源码（保留原路径以兼容旧版工具与对照协议） |

> **说明**：录制数据集（`K230_Dummy_USB/datasets/`）、模型权重（`K230_Dummy_USB/runs/`、`*.pt`）、Wi-Fi 私有凭据（`calibration_data/imitation/local_wifi.json`）、固件大镜像（`*.img`）及单次运行日志均已在 `.gitignore` 中严格排除，绝不提交到远程仓库。

---

## 快速上手

### 1. 运行离线测试与安全门扫描（无需连接硬件）
```powershell
$env:PYTHONPATH='K230_Dummy_USB\.venv-workbench\Lib\site-packages'
python -m pytest K230_Dummy_USB/tests/test_imitation.py K230_Dummy_USB/tests/test_tele_stream.py K230_Dummy_USB/tests/test_dummy_robot_api.py K230_Dummy_USB/tests/test_leader.py -q
python K230_Dummy_USB/tests/safety_scan.py
```

### 2. 双视角遥操作数据采集（`cam_top` + `cam_wrist`）
```powershell
$env:PYTHONPATH='K230_Dummy_USB\.venv-workbench\Lib\site-packages'
# 先不带 --execute 安全演练检查画面，确认无误后加 --execute I_UNDERSTAND_MOTION 启动真机跟随
python K230_Dummy_USB/tools/imitation/record.py --task pick_cube_v2_dual --cameras cam_top,cam_wrist --execute I_UNDERSTAND_MOTION
```
浏览器打开 `http://127.0.0.1:8766/` 即可实时监看双路画面并用 `R / S / D` 快捷键录制、保存或丢弃；采完点击 **“打包上传 ZIP”** 会自动将最新训练脚本一并打入压缩包。

### 3. 云端 GPU 训练 ACT V2（AutoDL / Colab）
```bash
unzip -q pick_cube_v2_dual.zip
python train_act.py --data_dir ./pick_cube_v2_dual --out_dir ./runs/pick_cube_v2_dual --epochs 200 --batch_size 32
```

### 4. 本地真机闭环部署（自动识别 V1 / V2 权重与单/双视角）
```powershell
$env:PYTHONPATH='K230_Dummy_USB\.venv-workbench\Lib\site-packages'
python K230_Dummy_USB/tools/imitation/eval_policy.py --checkpoint K230_Dummy_USB/runs/pick_cube_v2_dual/best.pt --execute I_UNDERSTAND_MOTION
```

更多详细文档请参见 [`项目导航.md`](项目导航.md)、[`K230_Dummy_USB/README.md`](K230_Dummy_USB/README.md) 与 [`K230_Dummy_USB/docs/IMITATION_LEARNING_GUIDE.md`](K230_Dummy_USB/docs/IMITATION_LEARNING_GUIDE.md)。
