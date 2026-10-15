# 上位机工作台深度优化：交付与验收报告（2026-10-15）

分支 `feat/workbench`（基于 `fix/grasp-field-tuning`，未推送、未合并），本轮提交：
`19711d5`、`81b576a`、`37582d3`、`06a43f5`、`e5e4354`。设计细节见 `workbench/README.md`。

> **结论先行**：代码层面的修复、幽灵臂预演、模型与界面升级已完成，并通过离线自动化测试和
> 模拟器目视验证。**规格要求的 30 次连续实机抓取验收没有进行**——10-15 全天 COM11 不存在
> （K230 未接入），且执行模式抓取需要动臂授权与现场监护。因此本报告**不宣称验收通过**。

---

## 1. 问题根因报告

### 1.1 抓取过程中模型“短暂消失”

| 项 | 内容 |
|---|---|
| 现象 | 抓取任务进行中，3D 实际臂隔几秒消失一次，下一次读到关节角后又出现 |
| 根因 | 旧 `_animate` 用 `Snapshot.angles_deg` 驱动实际臂；该字段只在读数 ≤ 4 s 时给出，否则为 `None`，旧代码遇到 `None` 就隐藏整台实际臂。抓取任务独占串口时遥测暂停，关节角只在 `auto_grasp._joints()` 被调用时刷新；识别、IK、路径校验之间的间隔常 > 4 s |
| 复现 | 离线脚本按旧规则回放任务时序：任务间隔第 **3.94 s** 实际臂被隐藏 |
| 其他可能 | 资源重新加载、NaN 姿态也会造成闪烁，本轮一并加了防护；但复现表明仅 4 s 规则本身就足以让模型消失 |
| 修复 | 实际臂始终用最后一个有效实测值渲染，过期/断线只加标注；NaN/Inf/长度错误样本在 `_publish_angles` 入口拒绝并计数，`RobotRig.set_joints` 再校验；每帧只更新 7 个连杆坐标系（`server.atomic()` 一次提交）。没有用延时或刷新场景掩盖 |

### 1.2 本轮额外发现并修复的问题

1. **模拟数据写进实机日志**：`DummyCli` 把事件日志写死为 `calibration_data/cli_events.log`，
   测试、`--sim` 模式、演示脚本的模拟记录（如 `hand close`、`movej 0 0 90 0 0 0 → True`）都混进了
   实机日志，违反“禁止用模拟数据伪装真实反馈”。现在只有真实串口才写该文件。
2. **未收到实测值时用占位姿态冒充实际臂**：串口未连接时 7 个连杆都停在原点，堆成一个像真实姿态的
   模型。现在第一次有效实测之前实际臂、TCP、相机视锥均不显示，并标注“尚无实测关节反馈”。
3. 颜色偏亮：glTF `baseColorFactor` 要求线性色，之前直接传了 sRGB 值，已转换。
4. 测试竞态：`test_scene_rejects_non_finite_pose` 未等首帧就断言，合跑时偶发失败，已修。

---

## 2. 具体修改清单

| 文件 | 修改 |
|---|---|
| `workbench/app.py` | 实际臂永不隐藏 + 过期/断线/无反馈标注；幽灵臂每帧由 `GhostController` 驱动；机型抬头、图例卡；视角预设 |
| `workbench/link.py` | `PlanState` 规划状态（与实测完全分离）；`publish_plan/update_plan/clear_plan`；无效样本拒绝计数；夹爪脉宽解析；“执行中”只显示用户命令 |
| `workbench/ghost.py`（新） | 幽灵臂纯逻辑状态机：分段插值、预演停留、到位隐藏、失败保持 3 s |
| `workbench/grasp_hooks.py`（新） | 工作台任务线程内临时挂钩 `auto_grasp`：阶段、实测关节、规划、路径校验、MoveJ 前预演、夹爪；退出时全部恢复，CLI 不受影响 |
| `workbench/scene.py` | 重写：PBR 网格、环境贴图与阴影、示意夹爪随脉宽张合、规划路径/目标方块/状态标注、首个实测前不显示实际臂 |
| `workbench/cad_build.py` | 体素焊接 + 按原始面数分配预算减面；幽灵臂低细节网格；材质分类；manifest v4 |
| `workbench/robot_model.py` | `mesh_set(appearance, lod)`、`base_frames_m` |
| `workbench/ui_html.py` | 重写：Times New Roman + 微软雅黑字体栈（元素级覆盖 viser 写死的字体）、等宽数字、双语卡片、关节行程条 |
| `cli/main.py` | `EVENT_LOG_PATH`：只有真实串口写实机日志 |
| `cli/session.py` | `active_labels()` |
| `tests/test_workbench_twin.py`（新）、`tests/conftest.py`（新） | 见第 5 节 |
| `workbench/README.md` | 渲染管线、根因、幽灵臂逻辑 |

未改动 `tools/grasp/auto_grasp.py`（工作区里它的未提交改动属于另一会话，本轮没有碰）。

---

## 3. 渲染资源说明

| 资源 | 来源 | 处理 | 结果 |
|---|---|---|---|
| V2 视频款 Dummy-B（默认外观） | `1.Dummy V2任同学整理/.../Dummy-B v2装配体.step` | cascadio 0.05 mm/0.2 rad 细分 → 子装配体分连杆 → 0.3 mm 焊接 → 减面 → 30° 平滑法线 | 143.4 万 → **26.1 万面**；幽灵臂 6.0 万面；含 42/35 步进电机、GT2 带轮、minif-11/min8 谐波减速机；稚晖君配色 |
| 稚晖君原版 v164 | `稚晖君版本/Dummy-Robot-main/4.Model/Dummy v164.step` | 同上 | 68.4 万 → **21.5 万面**；幽灵臂 6.0 万面；含电机、CSF 减速器、主控板 |
| 简化外壳 | dummy-auk ROS2 描述包 STL | 直接加载 | 只有外壳 |
| 标定纸 | `vision_calibration_active.json` 的 `T_base_board` | 贴图平面 | 与抓取实际用的模型一致 |

- **运动学一致性**：URDF 与固件 FK 逐项一致（TCP 差 < 1e-9 mm）；谐波减速器中心到固件关节轴
  ≤ 1.09 mm（Dummy-B）/ 0.00 mm（v164），由 `tests/test_workbench_model.py` 与 manifest 校验。
- **材质与光照**：按零件类别分 PBR（金属 0.85/0.30、电机 0.55/0.42、塑料 0/0.52 等，metallic/roughness），
  sRGB → 线性；studio 环境贴图 + 投影阴影；WebGL 默认 MSAA 抗锯齿；按需渲染（静止时不重绘）。
  没有做 SSAO 等后处理。
- **资源缺口（如实说明）**
  1. **夹爪没有 CAD**：两套 STEP 都不含实际在用的夹爪。现在是按实测尺寸画的示意件（法兰→夹爪中心
     125 mm、指尖再 +15 mm，开口由舵机脉宽插值），只表达张合和 TCP 位置，外形不真实。
  2. K230 相机支架、线缆没有建模；相机只画了标定得到的视锥。
  3. 没有稚晖君 Dummy Studio 的原始渲染资源；“稚晖君配色”是按其原版 STEP 颜色映射到 V2 零件上的近似。
  4. 规格要求的“碰撞检测”只覆盖 `auto_grasp` 原有的路径校验；3D 场景本身不做网格碰撞检测。

---

## 4. 幽灵臂逻辑说明

**四类状态分离**：实测反馈（`_publish_angles`）→ 实际臂；规划/目标（`PlanState`）→ 幽灵臂、路径、
目标方块；控制执行（`auto_grasp` 原函数，全部安全检查不变）→ 阶段进度；可视化（`GhostController`）
→ 每帧插值。幽灵数据从不写入实测姿态，实测值只用作动画起点和“已到位”判断。

**抓取时序**：

1. `make_plan` 返回 → 发布整段规划（接近悬停位 → 下降到抓取位 → 抓取后抬升）和目标方块，
   幽灵臂依次预演，每点停 0.6 s，青绿色，标注“规划预演”；
2. `validate_collision_path` 通过 → “规划预演·已校验”；抛异常 → 红色“失败：原因”，异常照常上抛；
3. 每段 `GraspRunner.move` 前：目标有限且在限位内 → 读实测起点 → 发布“下一目标” →
   等 **1.0 s**（幽灵动画最长 0.8 s）→ 调用原函数发送 MoveJ；目标非法时不预演，交给原函数拒绝；
4. 到位后实测与目标重合 → 幽灵臂隐藏；移动失败/取消 → 红色保持 3 s 后清除；任务结束 → 清除。

**颜色**：蓝 = 手动目标（未发送）；青绿 = 规划预演 / 下一目标；红 = 失败。全部半透明，不投影。
**唯一的时序影响**：每段 MoveJ 前多 1 s 等待。

> 10-15 晚更新：幽灵动画上限改为 0.35 s、预演等待改为 **0.45 s**（`ghost.MAX_SEGMENT_S` /
> `grasp_hooks.PREVIEW_LEAD_S`），同时 `execute_joint_path._remote` 去掉每次调用约 0.3 s 的串口静默等待
> （改用带序号的唯一结果标记，见 `tests/test_remote_exec.py`）。“幽灵臂先到”的保证不变；上面的数字是验收当时的值。
**目视验证（模拟器，非实机）**：在端口 8093 用模拟器按相同事件序列运行，截图确认幽灵臂先于
实体臂到达各段目标、标注与目标方块正确、过渡无瞬移。

---

## 5. 测试报告

### 5.1 自动化测试（离线，全部基于模拟器/桩，不访问硬件）

| 套件 | 结果 |
|---|---|
| 工作台虚拟环境：`test_workbench_model/link/twin`、`test_cli`、`test_cli_rpc`、`test_auto_grasp` | **114 passed, 1 skipped**（竞态修复后同组合连跑 3 次均通过） |
| 全局 Python：`pytest tests` | **431 passed, 8 skipped**（跳过的是依赖 viser 的用例，它们在虚拟环境中运行） |
| `make test`（C 协议/安全测试、语法检查、脚本测试） | **EXIT=0** |

与本轮相关的关键用例：

- `test_model_stays_visible_through_task_gaps_and_disconnects`：6 s 无读数的任务间隔 + 断线，期间每 10 ms 检查，实际臂一次都没有隐藏，渲染对象没有重建；
- `test_actual_arm_hidden_and_labelled_until_first_measurement`：无反馈时不显示占位姿态；
- `test_invalid_joint_samples_are_rejected_and_counted`、`test_scene_rejects_non_finite_pose`：NaN/Inf/长度错误被拒绝，显示姿态不变；
- `test_grasp_preview_leads_motion_and_never_touches_measured_pose`：MoveJ 在发布目标 ≥ 0.8 s 后才发送，规划数据不影响实测姿态；
- `test_failed_move_marks_plan_failed`、GhostController 时序/失败/清除/到位用例；
- `test_hook_points_exist_in_auto_grasp`：`auto_grasp` 重构导致挂钩点缺失时任务前拒绝运行；
- `test_simulated_serial_never_writes_real_event_log`：模拟串口不写实机日志。

### 5.2 实机测试

| 项 | 状态 |
|---|---|
| 30 次连续完整抓取（规格验收门槛） | **未进行** |
| 只读预览抓取（不动臂） | **未进行**（COM11 不存在） |
| 10-14 串口句柄竞态修复的实机复测 | **未进行** |

`calibration_data/cli_events.log` 显示 10-15 00:00 起持续“无法打开 COM11”，当天没有任何实机数据。

---

## 6. 验收结论

| 验收项 | 结论 |
|---|---|
| 模型消失根因定位与修复 | 代码已修复，离线回归覆盖；**实机未验证** |
| 幽灵臂先于实体臂预演、虚实分离、失败/取消/不可达处理 | 已实现，自动化测试 + 模拟器目视验证；**实机未验证** |
| 高保真模型（结构、电机/减速器、关节轴、PBR、阴影） | 已完成；**夹爪为示意件**（无 CAD） |
| 工业化界面（Times New Roman、字号层级、布局） | 已完成，浏览器截图确认 |
| 不阻塞控制、兼容 dummy_cli / K230 视觉 / 抓取流程 | CLI 与 auto_grasp 测试全部通过；渲染在浏览器按需进行，与串口线程分离 |
| **30 次连续实机抓取无模型消失** | **未达成（未测试）** |

**总体：未通过最终验收**，待实机测试。下一步需要用户：

1. 接上 K230（COM11），确认 J4 零点（断电后可能跳变）与电机已使能；
2. 先跑若干次**只读预览**（不动臂）确认幽灵预演与实测显示；
3. 授权并在现场监护下跑 30 次执行模式抓取，记录每次结果（`calibration_data/grasp_runs/` 与事件日志），
   期间观察模型是否消失、幽灵臂是否先行。
