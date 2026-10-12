# K230 + Dummy V2 具身智能开发路线图

更新日期：2026-09-28

本文基于当前已经验证的代码和 Dummy V2 REF 固件源码，定义从“电脑端可控”走向
“K230 脱机视觉抓取”的实施顺序。当前阶段只完成架构核对和路线规划，不启用自动运动。

## 1. 当前结论

当前系统已经具备以下可靠基础：

- K230 外部 OTG 作为 USB Host，Dummy 枚举为 `/dev/dummyusb0`；
- Fibre 描述、CRC、336 个端点、ACK、超时、断线重连和协议缓存已经验证；
- K230 已有带运动/维护安全门的类型化机器人 API；
- Dummy 固件内部已有六轴 FK/IK，`move_l(X,Y,Z,A,B,C)` 会在 STM32 内求逆解；
- K230 视觉已经能输出经过多帧确认的五色目标中心 `(cx, cy)`；
- PC CLI、K230 控制器、视觉服务和本地 PCA9685 夹爪可以独立运行。

当前还不能安全抓取。缺失的核心不是“再加一条运动命令”，而是以下闭环：

1. 相机内参和畸变参数；
2. Camera 坐标系到 Robot Base 坐标系的变换；
3. 单目深度/工作平面模型；
4. 目标坐标有效性、工作空间和碰撞安全检查；
5. 运动完成确认，而不是只确认 Fibre ACK；
6. 可中止、可恢复的抓取任务状态机。

因此必须先完成标定和坐标验证，再开放视觉到运动的通路。

## 2. 当前真实数据流

### 2.1 电脑人工控制链路

```text
Windows Dummy CLI
    -> COM11 / UART3 / CanMV REPL RPC
    -> dummy_controller.py
    -> dummy_robot.py
    -> dummy_fibre.py
    -> /dev/dummyusb0
    -> RT-Smart CherryUSB Host
    -> Dummy V2 STM32 Fibre
    -> CAN 关节电机
```

Fibre ACK 只表示 Dummy 接收了请求。当前代码已经明确提示：ACK 不等于机械臂物理动作
完成。后续任务层不能把 `move_j()` 或 `move_l()` 返回当成“已到位”。

### 2.2 当前视觉链路

```text
vision_service.py（用户手动启动）
    -> vision_main.py / VisionSession
    -> ColorDetector
    -> 400x240 RGB565 图像
    -> LAB Blob + 冲突消解 + 多帧跟踪
    -> detections[{color, cx, cy, area, confidence, ...}]
    -> VisionBridge 选择目标并报告 Dummy 在线状态
```

`VisionBridge` 目前按设计保持 `actuation_enabled=False`，不包含任何 Fibre 写调用。
这个隔离是正确的，在标定和真机坐标验证通过以前必须保留。

### 2.3 夹爪链路

当前存在两个不同的“手/夹爪”接口，必须继续明确区分：

- `gripper.py`：K230 通过 I2C/PCA9685 控制本地 MG996R，当前项目实际使用；
- `DummyRobotAPI.hand`：Dummy STM32 通过 CAN 控制其固件定义的 hand 节点。

自主抓取第一版使用本地 `gripper.py`，不把两个接口混为一谈。

## 3. 已有模块职责

| 模块 | 当前职责 | 结论 |
|---|---|---|
| `canmv/boot.py` | 安全启动 Dummy 监控 | 保留，不自动启动视觉或运动 |
| `canmv/dummy_interface.py` | 336 端点静态目录和类型检查 | 直接复用 |
| `canmv/dummy_fibre.py` | Fibre 打包、ACK、CRC、超时 | 直接复用，不修改协议 |
| `canmv/protocol_cache.py` | 快速协议身份校验 | 直接复用 |
| `canmv/dummy_robot.py` | 类型化六轴/主控/关节 API | 作为底层机器人驱动 |
| `canmv/dummy_controller.py` | USB 状态机、互斥锁和安全门 | 所有运动必须经过这里 |
| `canmv/vision_service.py` | 手动启动/停止视觉后台任务 | 继续作为视觉生命周期入口 |
| `canmv/vision_bridge.py` | 稳定目标选择，只观察 | 标定完成前保持只观察 |
| `K230/_Color_Blocks/color_detect.py` | 五色检测和多目标跟踪 | 直接提供像素目标 |
| `K230/_Color_Blocks/gripper.py` | PCA9685 夹爪 | 后续由统一机器人门面调用 |
| `cli/*` | PC 彩色终端、命令解析和 RPC | 作为调试/标定操作入口 |
| `tools/upload_canmv_files.py` | 原子上传并校验 K230 文件 | 后续扩展新模块清单 |

## 4. 当前缺失环节

### 4.1 相机模型缺失

当前代码只定义了 `400x240` 处理分辨率、180 度翻转和检测 ROI，没有以下数据：

- 相机矩阵 `K = [fx, fy, cx, cy]`；
- 畸变系数；
- 相机型号、镜头和焦距记录；
- 标定时的分辨率/翻转/裁剪版本绑定。

标定结果必须严格绑定当前 `400x240` 通道和 `ROTATE_180=True`。改变镜头、焦距、
分辨率、翻转方式或相机安装位置后必须重新标定。

### 4.2 Eye-in-Hand 外参

实物相机安装在 J6 旋转轴之前的腕部壳体，固定外参为 `T_wrist_camera`。2026-09-29
已使用 6 个拟合姿态和 2 个独立检查姿态通过验收：拟合平移 RMS `1.954 mm`，独立
检查最大平移误差 `6.596 mm`、最大旋转误差 `2.438°`。在运行时像素射线与工作
平面转换接入前，视觉桥仍只观察，不发送运动命令。

旧流程得到的 `T_base_camera` 只对应拍照瞬间的相机位姿；相机随机械臂运动后它不再
成立，已经标记失效。正确固定量是腕部安装坐标系到相机的 `T_wrist_camera`，运行时
相机位姿为 `T_base_camera(q) = T_base_wrist_before_j6(q1..q5) * T_wrist_camera`。

### 4.3 AprilTag 能力尚未确认

本机旧 K230 SDK、当前工程和本地文档均未发现 `find_apriltags()`。PC 环境已经确认：

- Python 3.11.6；
- OpenCV 4.13.0；
- NumPy 2.4.1；
- `cv2.aruco.DICT_APRILTAG_36h11`、`solvePnP()` 和
  `calibrateRobotWorldHandEye()` 可用。

因此采用稳妥架构：PC 端 OpenCV 负责标定识别和矩阵求解；K230 端运行时不依赖
OpenCV，只加载求解后的少量浮点参数。后续可以额外验证 CanMV 板端 AprilTag，
但它不是第一版标定成功的前置条件。

### 4.4 深度缺失

单个像素 `(u,v)` 只确定一条空间射线，不能单独确定三维点。第一版抓取限定为固定
桌面上的方块，使用“射线与工作平面相交”求目标位置：

```text
pixel(u,v)
  -> K^-1 得到 Camera 射线
  -> T_base_wrist_before_j6(q) * T_wrist_camera 把射线变换到 Base
  -> 与桌面平面求交
  -> Base 坐标 (X,Y,Z_table)
```

同时保存一个像素到桌面 XY 的单应矩阵作为交叉验证。目标高度使用已知方块高度，
不是从单目图像猜测深度。

### 4.5 运动完成和当前位姿缺失

当前公开端点能读取六个关节角，但没有直接的 `is_moving` 或当前笛卡尔位姿端点。
后续需要：

- 轮询关节角并判断目标误差/连续稳定帧；
- 实现与 Dummy 固件一致的轻量 FK，用于显示和位姿复核；
- 为每个动作设置超时、中止条件和到位容差。

Dummy STM32 已经使用实际 DH 参数和解析 IK。第一版仍由 STM32 的 `move_l()` 求逆解，
K230 不重复实现另一套 IK，避免两个求解器和关节分支不一致。K230 的运动学模块先只
实现 FK、坐标约定和工作空间检查。

## 5. 目标软件架构

为避免破坏稳定代码，不立即移动现有通信模块，而是在其上新增分层门面：

```text
K230 Robot Controller

boot.py / main.py
|
+-- communication（沿用现有模块）
|   +-- dummy_controller.py
|   +-- dummy_robot.py
|   +-- dummy_fibre.py
|   +-- dummy_interface.py
|
+-- vision（沿用现有检测器，逐步收口）
|   +-- vision_service.py
|   +-- vision_bridge.py
|   +-- color_detect.py
|
+-- calibration（新增）
|   +-- calibration_data.py      # 校验并加载内参/外参/工作平面
|   +-- camera_geometry.py       # 像素射线、去畸变和坐标变换
|   +-- workspace_mapper.py      # 平面求交和单应矩阵
|
+-- kinematics（新增）
|   +-- frames.py                # Base/Camera/Tool/Target 坐标约定
|   +-- dummy_fk.py              # 与固件一致的轻量 FK
|
+-- motion（新增）
|   +-- robot_controller.py      # 统一 high-level API
|   +-- motion_monitor.py        # 到位、超时和中止确认
|   +-- safety.py                # 工作空间、速度、高度和授权检查
|
+-- task（新增）
    +-- grasp_task.py            # 可中止的抓取状态机
```

PC 端新增：

```text
tools/calibration/
|-- capture_client.py            # 请求 K230 保存/传回标定帧
|-- generate_board.py            # 生成带物理尺寸记录的标定板
|-- calibrate_intrinsics.py      # 相机内参
|-- solve_board_in_base.py       # 触碰点求 T_base_board
|-- prepare_eye_in_hand_dataset.py # 绑定图像、关节角和逐姿态板位姿
|-- solve_eye_in_hand.py         # T_wrist_camera
|-- validate_calibration.py      # 重投影和基座坐标误差

calibration_data/
|-- camera_intrinsics.json
|-- board_in_base.json
|-- eye_in_hand.json
|-- workplane.json
|-- manifest.json                # 相机、尺寸、分辨率和版本绑定
```

标定样本图片和大体积中间文件放在独立数据目录，不直接混入 K230 运行源码。

## 6. 分阶段实施与验收闸门

### 阶段 1：架构与基线（当前阶段）

交付：

- 当前数据流和模块职责核对；
- 标定、运动和任务层缺口清单；
- 目标目录和实施顺序；
- 保持 `VisionBridge` 只观察。

验收：现有离线回归测试继续全部通过，启动不自动运动。

### 阶段 2：Eye-in-Hand 标定

#### 2.1 固定硬件与坐标约定

- 相机刚性安装在机械臂末端，安装后不得相对末端松动；
- 定义 Base 的 `+X/+Y/+Z`，并在底座和工作台贴方向标识；
- 固定 `400x240`、180 度翻转、镜头焦距和相机安装；
- 使用 AprilTag 36h11 网格板，打印后实际测量标签黑框边长和标签间距；
- 标定程序独立运行，默认不初始化夹爪、不使能机械臂。

#### 2.2 相机内参

- 从当前 K230 相机通道采集 15～25 张不同位置和倾角的标定板图像；
- PC OpenCV 检测角点并求 `K`、畸变系数和重投影误差；
- 剔除模糊、过曝、边缘残缺和误差明显偏大的帧；
- 保存原始尺寸、旋转设置、板尺寸和求解版本。

建议初始验收标准：平均重投影误差不高于 1.5 像素；最终以实测抓取误差反向调整。

#### 2.3 末端到相机外参

第一版使用固定工作平面、同步关节角和多姿态照片：

1. 将 AprilTag 网格板固定在实际抓取平面；
2. 用机械臂工具中心依次触碰板上至少 4 个不共线特征点；
3. 记录这些点在 Dummy Base 下的 `(X,Y,Z)`；
4. 由触碰点求固定的 `T_base_board`；
5. 在至少 8 个不同末端位置和倾角下，同步记录六轴角和一张照片；
6. PC 对每个姿态用 AprilTag + `solvePnP()` 得到 `T_camera_board(i)`；
7. 使用至少 6 个拟合姿态求 `T_wrist_camera`，另留至少 2 个独立检查姿态。

```text
T_base_wrist_before_j6(q_i) * T_wrist_camera * T_camera_board(i) = T_base_board
```

板面配准继续使用 4 个拟合触点和 2 个独立检查触点；手眼求解另需多姿态照片，
不能把同一姿态下的重复照片当成独立手眼样本。末端拟合姿态应覆盖至少 30 mm
平移和 15° 旋转。

建议初始验收标准：桌面 XY 中位误差不高于 5 mm、最大误差不高于 10 mm，且误差
没有随图像位置呈明显单向增大。达不到时不进入运动集成。

#### 2.4 标定输出

`eye_in_hand.json` 至少保存：

- `T_wrist_camera` 4x4 矩阵；
- 逆矩阵 `T_camera_wrist`；
- 坐标轴、长度单位和旋转约定；
- 相机内参文件摘要；
- 标定板物理尺寸；
- 相机分辨率与旋转配置；
- 样本数、重投影误差和基座检查点误差；
- 生成时间和版本号。

### 阶段 3：运行时像素坐标转换

交付：

- K230 可加载且严格校验的标定文件；
- `pixel_to_table(u,v)`；
- `camera_to_base(Xc,Yc,Zc)`；
- 桌面平面射线求交和单应矩阵双路径对照；
- 越界、平行射线、负深度和过期标定拒绝机制。

验收时先只打印：

```text
[CALIB] 像素=(u,v) -> 基座=(X,Y,Z) mm  有效=True
```

人工将标记放到多个已知位置比较误差，不发送任何运动命令。

### 阶段 4：统一机器人控制门面

新增接口示例：

```python
robot.ready()
robot.home()
robot.move_joint(joints, wait=True, timeout_ms=...)
robot.move_pose(pose, wait=True, timeout_ms=...)
robot.open_gripper()
robot.close_gripper()
robot.stop()
robot.get_joint_state()
robot.get_pose()
```

该门面内部调用现有 `DummyController/DummyRobotAPI`，不直接拼接字符串，也不绕过
运动授权。`wait=True` 必须通过关节角到位/稳定判断，而不是仅等待 ACK。

验收顺序：只读状态 -> 单个已知安全 MoveJ -> FK 对照 -> 已知安全 MoveL -> 超时和
急停测试。每项真实运动都需要用户在现场明确确认后才执行。

### 阶段 5：自主抓取状态机

```text
IDLE
 -> INITIALIZING
 -> HOMING
 -> SEARCHING
 -> TARGET_LOCKED
 -> VALIDATING_TARGET
 -> APPROACHING
 -> DESCENDING
 -> GRASPING
 -> LIFTING
 -> PLACING
 -> RETURNING_HOME
 -> COMPLETE
```

任何阶段均可进入 `FAULT` 或 `EMERGENCY_STOP`。第一版只允许：

- 固定桌面；
- 一个目标；
- 已知方块高度；
- 固定末端朝向；
- 先到目标上方安全高度，再垂直下降；
- 低速度、有限工作区；
- 目标在下落前再次确认且未移动；
- 超时、目标丢失、Dummy 断线或标定无效立即停止任务。

### 阶段 6：脱离电脑运行

只有阶段 2～5 的真机验收全部通过后，才增加 K230 上电自主任务入口。默认启动策略
仍应是“通信和视觉就绪但运动锁定”，通过物理按键或明确的本地启动条件进入自主模式，
而不是上电立即运动。

## 7. 测试分层

### 可在电脑离线完成

- 矩阵乘法、求逆和坐标系单元测试；
- 合成相机模型的像素/平面交点测试；
- 标定 JSON schema、版本和损坏回退；
- FK 与 Dummy 固件参考样例对照；
- 运动门面参数、工作空间和状态机测试；
- 抓取任务的假机器人/假视觉测试；
- 安全扫描：开机和视觉循环不得自动调用运动 API。

### 必须连接真实 K230/相机

- 精确分辨率、翻转和畸变验证；
- 标定图片采集质量；
- 运行时矩阵计算性能和内存占用；
- 像素到桌面坐标的现场误差。

### 必须连接真实 Dummy 并在现场监护

- 工具中心触碰标定点；
- MoveJ/MoveL 到位判断；
- 工作空间边界和安全高度；
- 低速空抓、单目标抓取和异常中止。

## 8. 下一批具体工作

阶段 2 的第一批实现只做无运动基础设施：

1. 建立 `tools/calibration` 和 `calibration_data`；
2. 实现 AprilTag 36h11 标定板生成器；
3. 实现相机内参求解器和离线单元测试；
4. 增加 K230 标定帧采集入口，但默认不启动夹爪和机械臂；
5. 核对采集图像确实是运行识别所用的 `400x240`、相同翻转方向；
6. 在任何机械臂触点采集前先让用户打印标定板、测量实际尺寸并确认相机已刚性固定。

完成这批后再进行真实图片采集，不提前进入抓取动作开发。

### 2026-09-28 实施状态

已完成并通过离线测试：

- `tools/calibration/generate_board.py`；
- `tools/calibration/calibrate_intrinsics.py`；
- `canmv/calibration_capture.py`；
- A4、5x6、30 mm 标签、8 mm 间距的 AprilTag 36h11 SVG/PNG/JSON；
- 30 个生成标签的 OpenCV 回读识别；
- 合成相机观测的内参恢复测试；
- K230 采集器导入无副作用、显式启动、元数据和资源释放测试；
- 安全扫描确认采集器不连接 Dummy、不初始化夹爪、不包含运动调用。

当前已经完成相机内参、`T_base_board`、Eye-in-Hand `T_wrist_camera` 和板面命令
补偿；下一阶段是把当前关节角驱动的相机位姿和工作平面射线求交接入只读视觉验证。
