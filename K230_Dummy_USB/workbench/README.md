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

## 桌面版与安装包（Dummy K230 Studio）

`workbench/desktop.py` 把同一个 `WorkbenchApp` 放进独立窗口（Windows 自带的 WebView2，
pywebview 封装），像 DummyStudio 一样双击运行；没有 WebView2 时退回浏览器。关闭窗口即断开串口退出。

```powershell
.venv-build\Scripts\python -m workbench.desktop --sim        # 源码运行桌面版
powershell -ExecutionPolicy Bypass -File packaginguild_desktop.ps1 -Version 1.0.0
```

构建产物 `build\desktop\DummyK230Studio-Setup-1.0.0.exe`（约 58 MB，对方电脑无需 Python）：
PyInstaller 文件夹模式 + Inno Setup，按用户安装到 `%LOCALAPPDATA%\Programs\Dummy K230 Studio`
（运行时要写抓取记录/日志/设置，Program Files 无写权限）。开始菜单有“实机”和“模拟演示”两个入口。
内置的标定数据只在首次安装时放入，升级和卸载都不覆盖、不删除。打包环境 `.venv-build` 不继承全局
site-packages，只装 `packaging/requirements-build.txt`。

串口不再写死 COM11：启动时依次用上次保存的串口 → 自动识别 CH342（VID 1A86 / PID 55D2）的 B 通道
→ COM11；运行中可在“设备 → 串口连接”切换，选择保存在 `calibration_data/workbench/settings.json`。

## 界面

| 区域 | 内容 |
|---|---|
| 中间 3D | 实际臂（只由实测遥测驱动）、幽灵臂（规划/目标，见下）、规划路径、目标方块、标定纸、K230 相机视野（延伸到纸面）、夹爪中心与 20 s 轨迹；夹起的方块随夹爪移动；4 个观察位标记默认隐藏（视图里可打开） |
| 左 · 运动 | 六轴目标滑块、点动、速度、预设姿态（resting / 观察位 / 自存）、固件 Resting/Homing |
| 左 · 抓取 | 颜色 + 模式（只读预览 / 执行 / 临时放行+放置），阶段进度，取消，执行条件检查 |
| 左 · 视觉伺服 | 模式 A 视觉伺服抓取 / 模式 B 保持距离追踪、目标颜色、放置位置（A）、参数（距离、稳定时间、死区、灵敏度、速度、丢失超时、时长），开始 / 暂停 / 继续 / 停止，板端跟踪状态卡（见 `docs/VISION_SERVO_DUAL_MODE.md`） |
| 左 · 设备 | 夹爪、K230 视觉、Dummy 状态与使能、命令通道复位 |
| 左 · 命令 | 与 `dummy_cli` 相同的命令与检查（原始 `py` 禁用，运动/维护级命令需确认） |
| 右 · 状态 | 机型抬头、失能/解锁按钮、系统状态卡片、带限位行程条的关节表（橙=实测、蓝=目标、接近限位变黄）、末端位姿、图例、视角预设、外观与图层开关 |
| 右 · 曲线 / 日志 | 近 60 s 关节角曲线；与 CLI 相同的事件日志 |

字体：拉丁字母、数字、坐标、角度统一 Times New Roman（等宽数字 `tabular-nums`），中文回退到
微软雅黑 UI。viser 在组件里写死了 `-apple-system`，只改 CSS 变量无效，所以 `ui_html.FONT_STACK`
用元素级 `!important` 覆盖（SVG 图标除外）。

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

完整外观由 `python -m workbench.cad_build` 从 STEP 生成（首次启动自动执行，约 1 分钟，结果缓存在
`workbench/assets/`，不进 git，`SCHEMA_VERSION` 变化时自动重建）：

1. cascadio（OpenCASCADE）按弦高 0.1 mm / 角度 0.25 rad 细分 STEP，按 STEP 自带的子装配体
   （Base / Joint1 / Joint2&3 / …）把零件分到连杆，丢弃螺钉等紧固件；
2. **实际臂不焊接、不减面、不重新估算法线**：每个三角形和顶点法线都直接来自 OpenCASCADE，法线由
   曲面方程算出，B-rep 面之间不共享顶点，所以曲面光顺、棱边锐利（Dummy-B 103 万面、v164 49 万面；
   传给浏览器的 GLB 分别约 33 MB / 16 MB）。2026-10-15 之前先 0.3 mm 聚类、再减面到 18% 并重估法线，
   曲面被削成多棱面、平面出现黑色三角纹（用户反馈“表面凹凸不平”），已废弃；
3. 幽灵臂（半透明）仍用 0.6 mm 聚类 + 减面到 6 万面的低细节版本；
4. 按零件类别分 PBR 材质（金属 0.85/0.30、电机 0.55/0.42、PCB、塑料 0/0.52、深色塑料 0/0.62，
   括号为 metallic/roughness），颜色按 glTF 规范从 sRGB 转线性（`scene.srgb_to_linear`）；
5. 场景使用 studio 环境贴图 + 带阴影的默认灯光，桌面网格放在底座底面。

验收：每个谐波减速器中心离固件关节轴 ≤ 2 mm（Dummy-B 最大 1.09 mm，v164 为 0.00 mm），
见 `assets/*/manifest.json` 的 `reducer_axis_check`；`tests/test_workbench_model.py` 校验实际臂面数
等于细分面数、法线为单位长度。

**夹爪与 K230 开发板**（`gripper_model.py`）：两套 STEP 都没有这只夹爪，按 2026-10-15 用户提供的
俯视/侧视照片参数化建模——舵机平行四连杆夹爪：掌板、挂在 +x 侧的舵机、每侧两根平行连杆、带白色
夹持垫的手指。手指沿圆弧平移且始终平行，开口由舵机脉宽换算；夹 25 mm 时连杆竖直、指尖 140 mm、
夹持中心 125 mm（与标定一致），全开/全闭时指尖缩回 2～4 mm。

K230 相机（`gripper_model.k230_camera_parts`）装在 J5 结构件的电机上面（2026-10-16 用户确认），
挂在 J5 输出端连杆上：随 J5 转、不随 J6 转，与抓取用的手眼标定一致（标定以 J6 之前的腕部坐标系为
基准，光心在腕部轴线外约 67 mm）。镜头画在标定光心，开发板垂直于光轴，支架落到电机壳表面。
相机视野按标定内参与 k1/k2 从光心延伸到纸面，画出取景四边形和约 10% 不透明的填充。
尺寸为照片估计（±5 mm 级），外形细节（螺钉、减重孔）未建。拿到夹爪 STEP 后可替换。

简化外壳（ROS 描述包）的装配姿态对应固件运动学角 `(0, 0, 90, 0, 0, 0)`：该姿态下六个 CAD 关节轴与
固件轴全部平行，线距 0 / 0 / 0 / 2.6 / 2.0 / 0.9 mm（`tests/test_workbench_model.py` 校验）。

标定纸按 `vision_calibration_active.json` 的 `T_base_board` 绘制（贴图用 Pillow 生成；1.0.0～1.0.3
安装版因打包排除了 OpenCV 而只剩原点标签，1.0.4 起恢复）——这是抓取定位实际使用的
模型（约 4° 倾斜）；桌面网格放在 CAD 底座底面。触碰标定 `board_in_base.json` 的纸面比它低
约 28 mm，两者不一致，这里不做取舍，只显示抓取所用的那一个。

遥测：关节角 + 运动授权约 4 Hz（静止 3 s 后降到约 1.25 Hz），夹爪/视觉状态每 5 s。
高频遥测帧不写入 `cli_events.log`。面板只在内容变化时推送；新浏览器连接后的 4 s 内暂停面板刷新，
否则持续的界面更新会让浏览器首次构建 3D 场景慢 2～3 倍。

实际臂显示（`motion_display.MotionInterpolator`）：显示时间放在最新读数之前一个采样间隔，在相邻
两次实测之间线性插值，机械臂或幽灵臂在动时 60 fps、静止时 30 Hz 只查状态。只在渲染端插值，
不增加串口读取；永不外推，显示角不会超前到还没测到的位置；代价是比最新实测晚约 0.2～0.4 s。

夹起的方块（`link.HeldCube`，只供显示）：任务里夹爪闭合 → 方块随夹持中心移动；抬升后原位复查
仍见方块 → 画回原位；松爪 → 在标定纸上方则竖直落到纸面，在纸外（接收盒高度未标定）则不再显示。
任务中止保持最后状态，下一次抓取开始时清除。

## 串口独占交接（2026-10-14 实机故障）

抓取任务开始时要先停掉串口读线程（最多约 0.1 s）再把句柄交给任务。旧版本里监督线程在这段窗口
看到“串口未连接”就会自动重开串口，把交给任务的句柄关掉（任务首次写入即报 `OSError 9 句柄无效`），
任务结束交还时又在新串口上多起一个读线程，两个线程抢读让后续命令全部乱码超时。现在：

* `RobotLink._exclusive` 在发送锁内、借出串口**之前**置位，重连/轮询/重开都在同一把锁里先检查它；
* `cli.main.SerialConnection` 借出期间拒绝 `open()`；交还时若串口已被替换或读线程仍在，直接报错；
* 回归测试 `test_task_started_long_after_connect_keeps_its_handle` 模拟“启动数分钟后才开始任务”。

## 抓取时模型“短暂消失”（2026-10-15 根因与修复）

**根因**：旧版 `_animate` 用 `Snapshot.angles_deg` 驱动实际臂，而它只在关节读数新鲜（≤ 4 s）时给出，
否则为 `None`，旧代码遇到 `None` 就把实际臂整体隐藏。抓取任务独占串口期间遥测暂停，关节角只在
任务自己调用 `_joints()` 的阶段边界才刷新；识别/规划/路径校验之间的间隔常超过 4 s，于是实际臂被隐藏，
下一次读数到来又出现。离线复现：旧规则在任务间隔第 3.94 s 隐藏模型。

**修复**（不靠延时或重建场景）：
* 实际臂永远用 `last_angles_deg`（最后一个有效实测值）渲染，从不隐藏；
* 从未收到实测值时（如串口未插）实际臂、TCP、相机视锥都不显示，只标注“尚无实测关节反馈”，
  不用默认姿态冒充实测；第一个有效值到来后才出现；
* 读数过期 / 串口断开时只在模型上方加状态标注（“反馈过期 N s · 显示最后有效姿态”，任务中显示
  “任务进行中 · 关节读数 N s 前”）；
* `_publish_angles` 拒绝长度不为 6 或含 NaN/Inf 的样本并计数（`Snapshot.rejected_samples`），
  `RobotRig.set_joints` 再校验一次；
* 网格只在切换外观时创建一次，之后每帧只更新 7 个连杆坐标系的位姿（`server.atomic()` 内一次提交），
  不重复加载资源。

回归测试：`test_workbench_twin.py::test_model_stays_visible_through_task_gaps_and_disconnects`（6 s 任务间隔 +
断线）和 NaN 拦截用例。

## 幽灵臂（规划预演）

四类状态互相独立，各有各的数据源：

| 状态 | 数据源 | 显示 |
|---|---|---|
| 实测反馈 | `link._publish_angles`（遥测或任务里的 `_joints()`） | 不透明实际臂 |
| 规划/目标 | `link.PlanState`（`publish_plan` / `update_plan` / `clear_plan`） | 幽灵臂、路径、目标方块 |
| 控制执行 | `auto_grasp.GraspRunner.move`（原样执行全部安全检查） | 左侧阶段进度 |
| 可视化 | `ghost.GhostController`（纯逻辑）+ `scene.TwinScene` | 每帧插值，不瞬移 |

幽灵臂颜色：蓝色 = 手动目标（未发送）、青绿 = 规划预演 / 下一目标、红色 = 失败（保留 3 s）。
标注写明状态（“规划预演”“规划预演·已校验”“下一目标”“预览结果（未执行）”“失败：原因”）。

抓取流程中（`grasp_hooks.observe_grasp`，只在工作台任务线程里临时挂钩，CLI 不受影响）：

1. `make_plan` 返回后发布整段规划：接近悬停位 → 下降到抓取位 → 抓取后抬升，附目标方块中心；
   幽灵臂按顺序预演、每个路点停 0.6 s；
2. `validate_collision_path` 通过 → “已校验”；抛异常 → 红色失败，原异常照常向上抛；
3. 每次 `GraspRunner.move` 前：校验目标有限且在限位内 → 读实测起点 → 发布“下一目标” →
   等 `PREVIEW_LEAD_S`=0.45 s（幽灵动画最长 0.35 s）→ 调用原函数发送 MoveJ。所以幽灵臂一定先到；
   目标非法时不发布预演，直接交给原函数按原逻辑拒绝；
4. 到位 → 实测与目标重合后幽灵臂自动隐藏；移动失败 / 取消 → 红色失败；任务结束 → 清除。

幽灵数据从不写入实测姿态，实测姿态也不会被当成规划目标（`test_grasp_preview_leads_motion_and_never_touches_measured_pose`）。
唯一的时序改变是每段 MoveJ 前多 0.45 s 预演等待。

## 尚未包含

* K230 相机画面：USB 串口（115200）带宽不足以传视频，需要网络。2026-10-14 Codex 的只读诊断：
  网线接板载口后仍是 `network.get_dev_list() == ['w0','w1']`、`LAN().active() == False`、有线和
  无线都没有 IP，`LAN.active(True)` 无效；当前 CanMV v1.8 固件没有新版文档里的 `LAN_IF`；板内
  回环 `127.0.0.1:8088` 也报 `EHOSTUNREACH`。下一步应先查链路灯、路由器 DHCP 客户端表和
  与该板匹配的固件网络驱动，有 IP 后再做视频。（Codex 的 MJPEG 预览实现已按用户要求删除。）
* 笛卡尔拖拽目标（需要完整 6D IK）；检测到的方块实时投影到纸面。
* 夹爪与 K230 安装件的真实 CAD（现为按照片参数化建模）。

## 测试

```powershell
.venv-workbench\Scripts\python -m pytest -q tests/test_workbench_model.py tests/test_workbench_link.py tests/test_workbench_twin.py
```

链路与孪生测试使用 `simulator.py` 的离线 K230 模拟器，不访问硬件；它们验证的是逻辑与时序，
不能替代实机抓取记录。
