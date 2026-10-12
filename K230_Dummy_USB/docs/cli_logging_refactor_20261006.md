# CLI 日志重构交付与审计（2026-10-06）

本次改动范围是上位机 `dummy_cli.py` 及其调用的自主抓取流程。没有运行真实抓取，没有连接设备，也没有改变运动参数、视觉算法、限位判断、串口协议或抓取记录 JSON 字段。修改前的全部既有目标文件已逐一复制到 `_backups/cli_logging_20261006_before/`，并核对 SHA-256 一致；工程原本不是 Git 仓库。2026-10-08 的视觉日志收敛同时更新了设备端默认日志和上位机兼容过滤。

## 视觉串口简洁模式（2026-10-08）

视觉默认关闭逐帧候选、过滤统计、LAB 和耗时诊断（`K230/_Color_Blocks/config.py` 的 `DEBUG=False`）。保留目标锁定/丢失、遮挡告警、坐标质量、FPS 摘要、控制器状态和错误；Vision 摘要默认每 10 秒一条，控制器心跳默认每 10 秒一条，坐标摘要默认每 3 秒一条。需要排查算法时可临时把 `DEBUG` 改为 `True`，不会改变 LCD HUD 或动作禁用策略。

## 日志输出点审计

表中旧行号指备份版本。`auto_grasp.py` 的 `emit` 由原来的字符串前缀解析改为结构化类别与等级；`cli/main.py` 的普通事件、串口消息也通过同一个 `TaskLogger` 渲染。K230 设备端发送的原始文本没有改动。

| 旧文件:行号 | 原输出/来源 | 类别 | 等级 | 新输出形式 |
|---|---|---|---|---|
| `cli/main.py:243,255,263` | `_event` / RPC / 串口裸行 | SYSTEM、VISION、MOTION、STATUS | 随事件级别 | `[类别] 符号 说明`；原始 UART 另存 `cli_events.log` |
| `cli/main.py:273,289,298-312` | 断线、横幅、连接、通道探测 | SYSTEM | INFO、WARNING、ERROR | 连接状态与异常按严重度显示；横幅仍为 UI 文字 |
| `cli/main.py:317-348` | 命令发送与响应 | SYSTEM | INFO、WARNING、ERROR | 请求状态带类别、级别；命令回显保留 `[USER]` |
| `cli/main.py:358-388` | 抓取条件、参数拒绝 | SAFETY/SYSTEM | SUCCESS、WARNING、ERROR | 操作者可见的条件与拒绝原因 |
| `cli/main.py:396-421` | 抓取期间按 `[ERROR]` 前缀判别，结束重复提示 | 各业务类别 | 各级别 | 由 `TaskLogger` 直接输出；最终总结不重复成功文案 |
| `cli/main.py:435-499` | 输入、帮助、Demo、控制字符、退出 | SYSTEM | INFO、WARNING、ERROR | 普通事件经统一渲染；帮助/编辑器为 UI 文字 |
| `auto_grasp.py:536` | `[Vision] 服务已停止` | SYSTEM | SUCCESS | 仅 stop 返回 True 时称“已确认停止” |
| `auto_grasp.py:578` | `[Motion] …一次 MoveJ` | MOTION | INFO | 发送前写“指令待发送”；连续 3 次反馈误差 ≤0.3° 后写“已到达” |
| `auto_grasp.py:615-622` | HOLD 与恢复错误 | ACTION | WARNING、ERROR、CRITICAL | 区分“控制器接受保持指令”与“停止状态未复核” |
| `auto_grasp.py:654-656` | 相机观察位跳过/调整 | CHECK | WARNING、INFO | 预测净空与跳过原因 |
| `auto_grasp.py:695,733` | 目标坐标、运动前复核 | VISION | SUCCESS、NOTE | 目标 XYZ/轮廓误差，明确遮挡后不会取消既定路径 |
| `auto_grasp.py:717` | 板外放置位单行 INFO | SAFETY | WARNING | 分列已校验与未校验区域 |
| `auto_grasp.py:830,837,839` | stop、记录成功/失败 | SYSTEM、RECORD | ERROR、INFO | 终端仅显示记录文件名；完整路径入 DEBUG/文件 |
| `cli/terminal.py:159` | 终端原样写入 | 渲染层 | — | 非 UTF-8 编码时将图符降为 ASCII，其他字符安全替换 |

文本依赖检查：唯一按抓取日志字符串前缀 `"[ERROR]"` 判别的代码在原 `cli/main.py:397-399`，已移除。K230 设备日志解析依赖 `DEVICE_LOG_RE`，RPC 解析依赖结构化帧，心跳合并依赖原始状态内容；本次先解析/合并，再只改变显示，故这些输入格式不变。`tests/test_cli.py` 原有显示断言已按新标签更新。未发现运行代码把新终端文案反向解析为控制指令。

## 新 API 与运行方式

`cli/task_logger.py` 提供 `TaskLogger.event(category, message, level, details=...)`、`system/vision/target/check/motion/gripper/safety/record/action/debug`、`success/warning/error/critical`、`stage(key)`、`status(**fields)`、`summary(...)`、`trace(...)`。类别与等级独立，阶段总数由预览、普通抓取、抓取搬运三种实际流程列表计算。公开日志方法吞掉输出异常；文件写入使用有界队列与后台线程，日志文件为纯文本、含完整时间戳，并保留 DEBUG 内容。抓取日志位于 `calibration_data/grasp_runs/cli/grasp.log`，CLI 串口日志位于 `calibration_data/cli_events.log`。

使用 `python dummy_cli.py COM11 --log-level quiet|normal|debug` 或环境变量 `DUMMY_LOG`；`--no-color`、`NO_COLOR` 及非 TTY 输出会关闭 ANSI。DEBUG 终端显示毫秒时间戳，NORMAL/QUIET 不显示。旧 Windows 代码页对 `✓/⚠/→/═` 等图符无法编码时自动使用 `[OK]/[!]/->/=`。

后续按操作者反馈，抓取任务默认启用紧凑显示：NORMAL 把启动横幅缩成一行，不逐条打印阶段标题、MoveJ 到位确认、视觉停止和记录路径重复行；关键动作、安全警告、夹爪指令确认和最终状态仍显示。QUIET 更少。DEBUG 与日志文件保留完整阶段、反馈到位和原始诊断内容。纯显示过滤，不影响阶段跟踪及失败阶段总结。

状态策略：维持原有 `HeartbeatCoalescer`，稳定心跳默认至少 9 秒才显示一条；`InteractiveTerminal` 的锁和输入行重绘避免异步消息覆盖正在编辑的命令。串口原始文本在文件中留存，设备端默认心跳改为 10 秒；上位机还会在普通模式隐藏旧版 Vision 的逐帧诊断，DEBUG 模式恢复显示。没有在 MoveJ 反馈轮询中新增逐次输出。

## 真实离线回放输出

以下六份文本均由 `python -m tools.demo_cli_logging` 实际运行生成，数据和动作状态是**模拟回放**，不是现场抓取证明：

- [NORMAL 成功完整输出](cli_logging_examples/normal_success.txt)
- [NORMAL J3 超限完整输出](cli_logging_examples/normal_j3_error.txt)
- [DEBUG 完整输出](cli_logging_examples/debug_success.txt)
- [QUIET 完整输出](cli_logging_examples/quiet_success.txt)
- [cp936 / 无 ANSI 降级完整输出](cli_logging_examples/cp936_fallback.txt)
- [Ctrl+C 取消完整输出](cli_logging_examples/cancelled.txt)

可复现命令示例：`python -m tools.demo_cli_logging --scenario error --mode normal`。脚本仅调用日志渲染器，不导入控制器、不打开 COM 端口。回放中“已到达”和“RESTING”是传给日志层的模拟证据；真实流程只在关节反馈连续确认后输出到位，在最终角度复核后输出 RESTING。夹爪脉宽返回只证明指令执行，输出明确保留“未验证物体是否夹持/落位”。

## J3 180.002° 专项分析

1. `tools/grasp/auto_grasp.py:_joints` 的严格比较是 `value > JOINT_MAX[index]`；J3 上限为 180°，`RESTING_JOINTS_DEG[2]` 也恰为 180°。当前版本**此前已存在** `RESTING_FEEDBACK_TOLERANCE_DEG=.6` 和 `RESTING_LIMIT_OVERSHOOT_TOLERANCE_DEG=.25`：仅当整机接近 resting 且最大越限 ≤0.25° 时，主机规划值裁剪至边界。此次日志任务没有改这两个数、比较符或 resting 位姿。
2. 数据链路为 Dummy Fibre 单关节 angle 端点的 IEEE-754 little-endian 32 位浮点数 → K230 `motor_angles()` → 对 J3 加 `KINEMATIC_REST_OFFSETS_DEG[2]=180` → `joint_angles(True,60)` → 上位机 REPL 文本与 `ast.literal_eval` → NumPy float → `_joints` 比较。底层固件的编码器计数、减速比、内部弧度换算与量化分辨率在当前源码中不可见，不能据此断言 0.002° 纯属浮点误差。180° 附近 float32 的一个 ULP 约 0.000015°，0.002° 大约 131 ULP；反馈抖动或固件换算更值得实测排查。
3. 示例中的六轴角度 `[0.145, -74.902, 180.002, 0, 0, 0.492]` 与 resting 最大偏差 0.492°，J3 越限 0.002°。按**当前代码**，它落入上述既有 resting 容差，会被裁剪用于主机规划，因此该报错只能作为历史回放或其他状态下的示例，不能声称现版本会以相同数据再次拒绝。
4. 建议先静止复读多组原始 motor angle 与 joint angle，计算 J3 抖动分布，并确认机械硬限位余量。长期更稳妥的设计是把 resting 目标从软件上限移开适当角度，并重新校验净空；若采用反馈容差，也应基于测得分辨率与抖动，而非仅凭 0.002° 示例拍数值。两者都需单独验收。本次未调整。
5. 180° 是本项目上位机 `JOINT_MAX` **软件限位**。现场机械硬限位的位置、余量以及容差对碰撞的影响没有足够数据，不能宣称安全。

## 尚未处理或仍需现场验证

- K230 固件侧 `canmv/status_logger.py`、`vision_service.py`、标定工具等生命周期和错误日志仍保留；视觉逐帧诊断已由 `config.DEBUG=False` 默认关闭，旧版设备输出也会被 PC 普通模式过滤并写入文件。
- `tools/grasp/first_yellow_grasp.py` 是旧独立脚本，仍直接 `print`；本次实际命令 `dummy_cli grasp ...` 不经过它。
- `HOLD` 指令被控制器接受不等于电机物理停止，因此异常总结显示 `UNKNOWN`。没有新增额外关节读数或影响恢复时序。
- 夹爪没有夹持力/物体在爪反馈，搬运后的实物状态只能在现场验证；成功总结是**指令序列成功**，不声称物块已抓稳或落位。
- 终端输出仍由 `InteractiveTerminal` 串行写入。抓取主流程日志不在反馈轮询内，通常不会拖慢运动；极慢或失效终端会被吞掉异常，但同步终端写入无法提供严格的零阻塞保证。

验证：`python tests/test_cli.py`（17 项）、`python -m unittest discover -s tests -p 'test_*.py'`（151 项）、`python tests/safety_scan.py`（PASS）；以上均为离线检查。
