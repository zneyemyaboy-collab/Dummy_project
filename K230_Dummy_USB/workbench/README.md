# Dummy V2 + K230 上位机工作台

基于开源库 [viser](https://github.com/viser-project/viser)（Apache-2.0，网页 3D + GUI，
RSS 2026 论文）构建的数字孪生上位机。后端是纯 Python，直接复用本仓库的
`DummyCli`、RPC 请求跟踪、命令解析、K230 运动授权和 `auto_grasp`，没有另起一套协议。

## 启动

```powershell
# 项目根目录双击 “启动上位机工作台.cmd”（首次会自动创建 .venv-workbench）
# 或手动：
cd K230_Dummy_USB
.venv-workbench\Scripts\python -m workbench --port COM11     # 连接实机
.venv-workbench\Scripts\python -m workbench --sim            # 离线模拟，不打开串口
```

浏览器打开 `http://127.0.0.1:8090/`。工作台独占 COM11；需要原始 REPL 调试时先关闭工作台，
再用原来的 `dummy_cli.py`。

## 界面

| 区域 | 内容 |
|---|---|
| 中间 3D | 实际臂（只由实体遥测驱动）、蓝色半透明目标臂、标定纸、K230 相机视锥、夹爪中心与 20 s 轨迹、4 个观察位 |
| 左 · 运动 | 六轴目标滑块、点动、速度、预设姿态（resting / 观察位 / 自存）、固件 Resting/Homing |
| 左 · 抓取 | 颜色 + 模式（只读预览 / 执行 / 临时放行+放置），阶段进度，取消，执行条件检查 |
| 左 · 设备 | 夹爪、K230 视觉、Dummy 状态与使能、命令通道复位 |
| 左 · 命令 | 与 `dummy_cli` 相同的命令与检查（原始 `py` 禁用，运动/维护级命令需确认） |
| 右 · 状态 | 失能/解锁按钮、系统状态卡片、带限位行程条的关节表（橙=实际、蓝=目标、接近限位变黄）、末端位姿、视角预设、外观与图层开关 |
| 右 · 曲线 / 日志 | 近 60 s 关节角曲线；与 CLI 相同的事件日志 |

## 安全语义

* 拖动滑块、载入姿态只改**目标**，按“执行 MoveJ”才发送；最大关节变化超过 30° 时再次确认。
* 每次 MoveJ 前先发送 `robot speed`（默认 10 °/s），两条命令都等 K230 返回成功才继续。
* 移动机械臂的命令要求关节反馈在 1.5 s 内；K230 端双重运动授权、关节限位保持不变。
* 同一时刻只有一个 RPC；遥测在用户命令排队时让路。请求超时会锁定通道，需在“设备”页复位。
* “失能 / 急停”在通道空闲时立即发送 `emergency-stop`；固件 Resting/Homing 等阻塞命令执行期间
  通道被占用，**必须使用实体急停**。
* 抓取任务独占串口（与 CLI 的 `grasp` 完全相同的代码路径），期间暂停遥测和自动重连，
  3D 由任务自身读取的关节角更新；“取消任务”等同于在 CLI 中按 Ctrl+C。

## 三维模型与固件运动学

`robot_model.py` 按 `canmv/dummy_kinematics.py` 逐项生成 URDF，URDF 关节值就是
`dc.joint_angles()` 返回的实际角，TCP 与固件 FK 的差 < 1e-9 mm。外观可在右侧“显示 → 外观模型”切换，
三种外观运动学完全相同：

| 外观 | 来源 | 内容 |
|---|---|---|
| V2 视频款（Dummy-B，默认，稚晖君配色） | `1.Dummy V2任同学整理/.../Dummy-B v2装配体.step` | 外壳 + 42/35 步进电机 + GT2 带轮 + minif-11/min8 谐波减速机；按用户要求套用原版配色（橙壳→红、白盖→黑、底座→灰、减速器/带轮→原版金属色，`cad_build.zhihui_color`） |
| 稚晖君原版（Dummy v164） | `稚晖君版本/Dummy-Robot-main/4.Model/Dummy v164.step` | 外壳 + Nema17/CRK543/PK513 电机 + MXL 带轮 + CSF 谐波减速器 + 主控板 + 底板 |
| 简化外壳 | dummy-auk ROS2 描述包 7 个 STL | 只有外壳件（没有电机/减速器），也用作蓝色目标臂 |

完整外观由 `python -m workbench.cad_build` 从 STEP 生成（首次启动自动执行，约 30 s，结果缓存在
`workbench/assets/`，不进 git）：按 STEP 自带的子装配体（Base / Joint1 / Joint2&3 / …）把零件分到
连杆，丢弃螺钉等紧固件，先焊接再减面到约 14 万面，按 30° 折角平滑着色。验收：每个谐波减速器中心离
固件关节轴 ≤ 2 mm（Dummy-B 最大 1.09 mm，v164 为 0.00 mm），见 `assets/*/manifest.json`。

简化外壳（ROS 描述包）的装配姿态对应固件运动学角 `(0, 0, 90, 0, 0, 0)`：该姿态下六个 CAD 关节轴与
固件轴全部平行，线距 0 / 0 / 0 / 2.6 / 2.0 / 0.9 mm（`tests/test_workbench_model.py` 校验）。

标定纸按 `vision_calibration_active.json` 的 `T_base_board` 绘制——这是抓取定位实际使用的
模型（约 4° 倾斜）；桌面网格放在 CAD 底座底面。触碰标定 `board_in_base.json` 的纸面比它低
约 28 mm，两者不一致，这里不做取舍，只显示抓取所用的那一个。

遥测：关节角 + 运动授权约 4 Hz（静止 3 s 后降到约 1.25 Hz），夹爪/视觉状态每 5 s。
高频遥测帧不写入 `cli_events.log`。面板只在内容变化时推送；新浏览器连接后的 4 s 内暂停面板刷新，
否则持续的界面更新会让浏览器首次构建 3D 场景慢 2～3 倍。

## 串口独占交接（2026-10-14 实机故障）

抓取任务开始时要先停掉串口读线程（最多约 0.1 s）再把句柄交给任务。旧版本里监督线程在这段窗口
看到“串口未连接”就会自动重开串口，把交给任务的句柄关掉（任务首次写入即报 `OSError 9 句柄无效`），
任务结束交还时又在新串口上多起一个读线程，两个线程抢读让后续命令全部乱码超时。现在：

* `RobotLink._exclusive` 在发送锁内、借出串口**之前**置位，重连/轮询/重开都在同一把锁里先检查它；
* `cli.main.SerialConnection` 借出期间拒绝 `open()`；交还时若串口已被替换或读线程仍在，直接报错；
* 回归测试 `test_task_started_long_after_connect_keeps_its_handle` 模拟“启动数分钟后才开始任务”。

## 尚未包含

* K230 相机画面：USB 串口（115200）带宽不足以传视频，需要网络。2026-10-14 Codex 的只读诊断：
  网线接板载口后仍是 `network.get_dev_list() == ['w0','w1']`、`LAN().active() == False`、有线和
  无线都没有 IP，`LAN.active(True)` 无效；当前 CanMV v1.8 固件没有新版文档里的 `LAN_IF`；板内
  回环 `127.0.0.1:8088` 也报 `EHOSTUNREACH`。下一步应先查链路灯、路由器 DHCP 客户端表和
  与该板匹配的固件网络驱动，有 IP 后再做视频。（Codex 的 MJPEG 预览实现已按用户要求删除。）
* 笛卡尔拖拽目标（需要完整 6D IK）；检测到的方块实时投影到纸面。

## 测试

```powershell
.venv-workbench\Scripts\python -m pytest -q tests/test_workbench_model.py tests/test_workbench_link.py
```

链路测试使用 `simulator.py` 的离线 K230 模拟器，不访问硬件。
