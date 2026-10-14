# K230 → Dummy V2 完整 Fibre USB Host 控制器

> 日常开发目录说明见 [docs/PROJECT_STRUCTURE.md](docs/PROJECT_STRUCTURE.md)。整个
> 工作区的当前工程、参考源码和归档资料见上一级 `项目导航.md`。
> 手眼标定、坐标转换、运动封装和自主抓取的实施顺序见
> [docs/EMBODIED_ROBOT_ROADMAP.md](docs/EMBODIED_ROBOT_ROADMAP.md)。

本项目实现 K230 通过 USB Host 连接 Dummy V2，并集成当前真机 Fibre 描述中的
全部 `0～335` 端点。协议目录由 Dummy REF 源码重建后，已用真机 descriptor
`22501` 字节和 CRC `0xD9E9` 双重核对。长期控制器开机只读取协议 endpoint 0
和设备序列号 endpoint 1、输出状态并监测连接；不会自动使能、回零、移动关节
或操作夹爪。

## 已核对的本机环境

- 开发板：CanMV K230 V3.0，1 GiB。
- 板上固件：CanMV MicroPython v1.8，底层为 RT-Smart。
- 日常开发：VS Code CanMV 插件，通过当前 OTG 线传脚本、文件并使用 REPL。
- 用户提供的 SDK 目录是：
  `C:\Users\liaoliusheng\Desktop\K230机器视觉\k230_sdk-main`。
- 该 SDK 内有 `configs/k230_canmv_v3_defconfig`，确实支持 CanMV K230 V3，
  但它是旧版“小核 Linux + 大核 RT-Smart”双系统 SDK，不是当前 CanMV v1.8
  固件使用的现代 RT-Smart-only 源码树。
- 已在现有 Ubuntu 22.04 虚拟机中增加独立 80 GB 动态构建盘，并按官方
  `canmv_v1.8.xml` manifest 同步 20 个固定版本项目。
- v1.8 源码、工具链和输出均位于构建盘 `/opt/k230build`，不依赖旧版 SDK。

结论：推荐方案已经使用与板上版本匹配的现代 v1.8 源码完成构建。旧 SDK 对
Linux 备选方案仍有用，但不能把其中编译的程序通过 CanMV 插件复制到当前 v1.8
的 `/sdcard` 后直接执行。

## 当前推荐架构

为了保留现有 CanMV v1.8 视觉开发方式，推荐的数据路径是：

```text
Dummy Native USB Bulk
        ↓
RT-Smart CherryUSB 自定义 Host class（usbh_dummy_fibre.c）
        ↓
/dev/dummyusb0
        ↓
CanMV usb.Serial("/dev/dummyusb0")（仅作为字节流包装器）
        ↓
MicroPython Fibre/RGB 客户端
```

这里的 `usb.Serial` 不代表 Dummy 是 CDC/串口设备。它只是 CanMV v1.8 已有的
通用文件描述符字节流包装器；真正的 VID/PID、interface 和 Bulk endpoint 匹配
由新增的 CherryUSB Host 驱动完成。

V3.0 板的外部 OTG Type-C 实际对应 USB 控制器 `dev0`；`dev1` 被板载
RTL8152 USB 网卡占用。第一版固件把 Host 绑定到 `dev1`，因此外部 OTG 口始终
不会生成 `/dev/dummyusb0`。修正版固件已改为：

- CherryUSB Host 使用 `dev0`；
- 关闭 `dev0` 的 USB Device/CDC 模式；
- CanMV REPL 改到 UART3，预期通过 POWER Type-C 后面的 CH342 通道调试。

因此烧录修正版后，外部 OTG 口只用于连接 Dummy，不能再作为连接电脑的 CanMV
USB REPL。日常脚本部署需要使用 UART3/CH342 通道，或重新构建 SD 分区资源。

## 文件结构

```text
rt-smart/usbh_dummy_fibre.c   v1.8 CherryUSB 自定义 Host class
rt-smart/SConscript.patch     把驱动加入 RT-Smart 构建
canmv/dummy_interface.py      336 端点静态目录、类型编解码和全量 schema 校验
canmv/dummy_fibre.py          Fibre、ACK、CRC、普通/长超时和无 ACK 复位请求
canmv/protocol_cache.py        绑定设备身份的可信协议缓存与周期性完整复核
canmv/dummy_robot.py          主控、6 轴、joint_all、hand、tuning 完整类型化 API
canmv/status_logger.py         COM11 时间戳、级别和运行时间日志
canmv/cli_rpc.py               请求 ID、返回值和异常的结构化 REPL 包装层
canmv/dummy_controller.py      状态机、重连、REPL API 与运动/维护双重安全门
canmv/vision_bridge.py         稳定目标选择、Dummy 在线状态关联；不发送控制请求
canmv/rgb_test.py             默认 dry-run；真机入口有双重口令保护
canmv/boot.py                 安全启动长期监测；不自动发送 RGB 写命令
canmv/main.py                 幂等兼容入口
rt-smart/v3p0-external-usb-host.patch
                              V3.0 外部 OTG=Host dev0、REPL=UART3 配置补丁
firmware/*.img.gz             已验证的 V3.0 完整 SD 卡压缩镜像
firmware/*.img                V3.0 完整 SD 卡镜像（烧录状态见下文）
firmware/*_ota.kdimg.gz       已验证的 OTA 备用镜像
tools/K230BurningTool-v2.2.5  官方 Windows x86_64 便携烧录工具
tools/k230_flash              官方命令行烧录器与 BootROM 切换工具
tools/upload_canmv_files.py   通过 `--port COM11` 部署并校验长期控制器文件

src/dummy_transport_libusb.*  旧双系统 SDK 的 Linux/libusb 备选后端
src/dummy_transport_usbfs.*   旧双系统 SDK 的 Linux usbfs 备选后端
src/dummy_protocol.*          C 版 Fibre/ACK/CRC/descriptor 校验
src/dummy_robot.*             C 版 RGB-only API
src/rgb_test.c                C 版默认 dry-run 入口

tests/test_dummy.c            C mock 离线协议测试
tests/test_canmv_protocol.py   CanMV Python 离线协议与异常映射测试
tests/test_canmv_controller.py 状态机、日志、超时阈值和重连测试
tests/test_protocol_cache.py   快速缓存、损坏回退和周期性完整复核测试
tests/test_vision_bridge.py    视觉目标选择、只观察策略与手动启动边界测试
tests/test_dummy_robot_api.py  全接口封包、参数校验、风险分级离线测试
tests/test_cli_rpc.py          PC/K230 请求 ID、超时和结果关联离线测试
tests/safety_scan.py           启动/视觉无自动动作与双重安全门扫描
```

## USB 与 Fibre 参数

- VID/PID：`1209:0D32`
- interface：`2`，class `0x00`，subclass `0x01`
- Bulk OUT：`0x03`
- Bulk IN：`0x83`
- MaxPacketSize：`64`
- RGB enable：参数 endpoint `306`，触发 endpoint `305`
- RGB mode：参数 endpoint `308`，触发 endpoint `307`
- MoveJ：参数 endpoint `310～315`，触发 `309`，bool 返回 `316`
- MoveL：参数 endpoint `318～323`，触发 `317`，bool 返回 `324`
- 全部端点：`0～335`，总计 `336` 个

每次函数调用都先写参数并核对 ACK，再写触发 endpoint 并核对 ACK。程序先从
endpoint 0 分块读取接口 JSON；根据真机单次响应上限，每次请求 30 字节数据并
精确读取 2 字节 ACK + 预期数据，避免 CanMV 串行封装为凑满 64 字节而在每次请求后
等待超时。随后动态计算 Fibre CRC16，并确认 RGB
schema。真机验证得到的当前 descriptor 长度为 `22501`、CRC 为 `0xD9E9`；长度、
CRC、全部端点路径/ID/类型/访问属性任一不匹配都会拒绝进入 `READY`。首次成功
后会在 `/sdcard/dummy_protocol_cache.json` 保存真实片段指纹和设备序列号；后续
连接通过 16 个均匀分布的只读片段、描述末尾和序列号快速复核。缓存缺失、损坏、
设备更换、指纹变化时自动回退完整校验；USB 瞬断或响应超时会保留可信缓存并在
重连后重试快速校验；每 20 次冷启动也强制完整复核一次。
静态 fallback 默认关闭，且即使手动启用也禁止机械臂控制。

## 安全约束

- 默认运行 `rgb_test.py` 和 C 版 `rgb_test` 都只打印 dry-run 帧，不打开 USB。
- 真机入口要求参数与完整确认口令同时匹配。
- 新版 `boot.py` 只启动连接监测、endpoint 0 descriptor 校验、endpoint 1 身份
  核对和 endpoint 0 健康检查；不会自动调用 RGB API。
- 视觉程序部署为 `/sdcard/vision_main.py`，生命周期服务部署为
  `/sdcard/vision_service.py`；二者都不会被 `boot.py` 或安全入口 `main.py`
  自动执行。用户手动执行 `vision start` 后也不会改变 PCA9685 夹爪状态；标定
  指针或其他工具必须持续夹紧，夹爪动作只能由后续显式状态机发出。
- 当前视觉桥只选择稳定目标、输出像素坐标并关联 Dummy 在线状态，明确保持
  `actuation=disabled`；尚未加入像素到机械臂坐标变换或关节动作。
- 所有 endpoint 在封包前经过 `0～335` 的已验证目录检查，未知端点一律拒绝。
- 开机、重连和视觉循环只允许读 descriptor、健康探测和状态输出。
- 运动接口默认锁定，需使用 `I_UNDERSTAND_MOTION` 临时解锁；断线、重连或
  `disarm()` 会立即重新锁定。
- 校准、复位、EEPROM/节点号、直接电流/速度/位置和 tuning 还需第二层
  `I_ACCEPT_MAINTENANCE` 临时授权。
- `set_enable(False)` / `emergency_stop()` 不要求解锁，成功后撤销全部授权。
- C 版旧工具继续保持 RGB-only，避免产生另一条没有 Python 安全门的运动路径。
- 单次超时不会重启 K230；连续三次协议失败进入 `FAULT`，随后限速重连。
- 拔线会关闭失效句柄并依次进入 `DISCONNECTED`、`RECONNECTING`。
- 历史真机测试只使用 mode `0、1、2`，随后在 `1、2` 间切换十次；根据
  Dummy 原始固件枚举，交互接口现支持 mode `0～5`。纯色模式 `3～5` 仍需在
  下一轮真机测试中分别确认实际灯效。
- 每轮真机测试都必须重新等待用户原样回复“已经完成换线并可以测试”，之后才可
  创建一次性 arm 文件或在 REPL 中运行真机入口。

## Windows 离线验证

在本项目目录执行：

```powershell
mingw32-make CC=gcc PYTHON=python test
```

该目标会检查 libusb 与 usbfs 两种 C 后端的语法，运行 C/Python mock 协议测试，
验证非法 endpoint、ACK、超时/断线映射、完整 336 端点 schema、状态机、日志、
重连、MoveJ/MoveL/关节/夹爪/调参封包和双重确认口令，并执行生产源码安全扫描。
测试桩遇到任何真实 USB 调用都会立即失败，并检查启动状态机中不存在自动 RGB
写调用。

## 长期控制器与 COM11 命令

源码启动后，COM11 会输出 `BOOTING → WAIT_USB → ENUMERATING → OPENING →
VERIFYING → READY`。第一次启动仍完整读取 22501 字节 descriptor，并生成可信缓存；
以后通常只需 18 次只读请求即可进入 `READY`，无需每次等待数分钟。完整读取期间
每约 4 KiB 输出一次进度。进入 `READY` 后每 3 秒输出一条状态心跳，每 5 秒通过
endpoint 0 做一次只读健康检查。默认不输出 TX/RX HEX。

在 CanMV REPL 中使用：

```python
import dummy_controller as dc
dc.help()
dc.status()
dc.stats()
dc.debug(True)       # 开启带时间戳的 TX/RX/ACK 细节
dc.debug(False)
dc.rgb_enable(True)  # 只有 READY 状态才允许执行
dc.rgb_mode(0)       # 0彩色、1白色渐变、2白色闪动、3红、4绿、5蓝
dc.reconnect()
dc.protocol_cache_status()      # 查看缓存、设备序列号和快速启动计数
dc.invalidate_protocol_cache()  # 清除缓存，下次连接强制完整校验
```

## 电脑端彩色交互 CLI（推荐）

直接使用 miniterm 时，K230 后台心跳可能插入尚未提交的 REPL 输入行。工程现在提供
独立的电脑端 CLI 显示层；它不修改 Fibre、USB Host 或机器人控制协议，只接管
COM11 的终端显示、输入缓冲和友好命令转换。

先退出所有占用 COM11 的 miniterm/串口助手，再在工程根目录运行：

```powershell
py dummy_cli.py COM11
```

也可以运行模块入口：

```powershell
py -m cli.main COM11
```

指定颜色的抓取命令（电脑端需安装 `numpy scipy pyserial`）：

```text
grasp status
grasp preview yellow
grasp yellow
grasp 红色
```

`grasp <颜色>` 集成寻找相机观察位、六帧完整目标锁定、25 mm 立方体顶面估计、
IK 和扫掠检查、接近、下降、1300 μs 夹持及抬升。每个运动阶段只有一条 MoveJ，
用真实关节反馈确认到位。颜色支持 `red/blue/skin/yellow/green` 及对应中文名。
`grasp preview <颜色>` 只在当前相机位启动识别和生成计划，不移动机械臂或夹爪。
执行时 CLI 暂停自己的串口读线程，复用同一连接；任务结束后恢复交互，
无需重启 K230。任务执行期间 `Ctrl+C` 中止后续动作并尝试保持当前位置，
不会自动松开夹爪。每次任务将记录写入 `calibration_data/grasp_runs/cli/`。

当前配置仍禁止自动运动：`gripper_tcp_active.json` 与碰撞包络保留此前碰板后的
失效状态；两次黄色方块的监督抓取已成功，但不构成全工作区碰撞验收。
因此当前 `grasp yellow` 会在串口交接前明确拒绝；`grasp preview yellow` 可用。
不能靠手动改 `active/measured` 标志解锁，需重新实测验收。
详细范围和部署说明见 [自主抓取命令](docs/AUTO_GRASP_CLI.md)。

CLI 默认使用 `115200` 波特率并向 CanMV REPL 发送 `CR` 回车；不再需要 miniterm
的 `--eol` 参数。Windows Terminal 与常见 Linux 终端会自动启用 ANSI 颜色；设置
`NO_COLOR` 或传入 `--no-color` 时自动降级为普通文本。可用参数：

```text
--baud 115200   指定波特率
--no-color      禁用颜色
--no-banner     隐藏启动横幅
--heartbeat-interval 9
                 可选：稳定心跳每 9 秒显示一次；默认仅状态变化时显示，0 表示每条都显示
--history-file <路径>
                 自定义命令历史文件
--no-history     本次不读取或保存历史命令
```

日志分类如下：

- `[USER]` 青色：电脑端提交的命令。
- `[HEARTBEAT]` 暗绿色：K230/Dummy 在线状态和低优先级周期心跳。
- `[INFO]` 浅蓝色：启动、协议、USB 与普通系统信息。
- `[SUCCESS]` 亮绿色：命令被接受或操作成功。
- `[VISION]` 紫色：视觉检测信息。
- `[ROBOT]` 黄色：Dummy、关节、夹爪和运动反馈。
- `[WARNING]` 黄色、`[ERROR]` 红色、`[DEBUG]` 灰色。

CLI 按字符维护独立的输入缓冲。后台日志到达时，会清除当前显示行、打印完整日志，
再恢复 `CMD >`、已输入内容和光标位置；因此心跳不会拆散用户命令。重复且状态
不变的心跳默认不重复显示；断线、告警、失败计数变化和状态
变化仍会立即显示，K230 的实际健康检测频率没有改变。上/下方向键可浏览历史命令，
左/右、Home、End、Backspace 和 Delete 可编辑当前行。中文按双列宽度计算，长命令
采用单行可视窗口，避免终端自动换行破坏日志重绘。输入部分
命令后按 `Tab` 自动补全；有多个候选时先补到公共前缀，再按一次 `Tab` 显示候选。
命令分类、帮助、参数提示与补全由同一份只读注册表生成，避免新增接口时四处维护。
补全范围包括主命令、各级子命令、枚举参数、帮助主题以及常用 `py dc.*` 控制接口。
`help <分类>` 显示分组，`help <完整命令>` 显示参数、单位、范围、风险和前置条件：

```text
help system
help robot
help vision
help robot speed
help joint 1 angle
```

常用快捷键：

```text
Ctrl+A     移到行首
Ctrl+E     移到行尾
Ctrl+U     删除光标前全部内容
Ctrl+W     删除前一个单词
Ctrl+R     反向搜索历史命令；重复按继续向前搜索
Ctrl+L     清屏并恢复当前输入
Ctrl+C     编辑时清除当前输入；抓取任务运行时中止后续动作
```

历史默认保存在 Windows 的
`%LOCALAPPDATA%\DummyRobotCLI\history.txt`，Linux 等系统保存在
`~/.dummy_robot_cli_history`；最多保留 200 条，连续重复命令只保存一次。

常用命令：

```text
help
help robot
help joint
help maintenance
status
stats
info
angles
auth
demo
debug on
debug off
rgb on
rgb off
rgb mode 0
rgb mode 1
rgb mode 2
rgb mode 3
rgb mode 4
rgb mode 5
reconnect
reopen
motion unlock 300
maintenance unlock 120
motion lock
robot enable
robot speed 20
robot accel 30
robot mode 2
movej 0 0 90 0 0 0
movel 100 20 200 0 90 0
hand status
hand enable
hand close
hand open
hand angle 15
joint 1 angle refresh
joint 1 temperature
emergency-stop
vision start
vision status
vision stop
repl cancel
py dc.homing()
clear
exit
```

`status` 等友好命令会自动导入 `dummy_controller`，无需先输入
`import dummy_controller as dc`。`repl cancel` 明确向 K230 发送 `Ctrl+C`，用于
清除遗留的 `...` 多行输入状态；电脑键盘上的 `Ctrl+C` 只清除本地当前输入，不会
误中断 K230。CLI 不绕过运动与维护安全锁；机械臂动作由
`dummy_controller.py` 检查，K230 本地夹爪由 `local_gripper.py` 复用同一运动授权
检查。未知命令不会发送。`py <单行Python代码>` 仅保留给开发调试。

本机实际夹爪连接在 K230 的 PCA9685 CH0，而不是 Dummy 固件的 CAN `hand`
端点。因此友好命令 `hand ...` 已指向真实夹爪：`hand close` 发送 1100us，
按 1300/1700us 实测点线性估算，空载开口约 10mm，尚未经尺量确认；
2026-10-12 操作者确认 1100us 的实际夹爪位置合适。
`hand grasp` 与自动抓取自 2026-10-14 起发送 1100us（与 `hand close` 相同）。同日先试
1300us，实抓时开口仍偏宽、没有夹住；更早的 1700us 实测开口约 45–50mm，同样夹不住
25mm 方块。
30°/2000us 为当前实测最大张开；显式 `hand angle 0` 或
`hand pulse 700` 才会使用 700us 全闭合端点。`hand enable` 只初始化 PCA9685，不会主动开合；
直接在 K230 Python 中调用 `local_gripper.close()` 仍是 700us 全闭合，CLI 不再调用它。
`hand disable` 会关闭 PWM、解除舵机保持力，手中有物体时可能掉落。除
`hand status` 外均须先执行 `motion unlock`。未接线的旧 CAN 端点仍可通过隐藏的
`dummy-hand ...` 命令调试，避免两个硬件后端再次混淆。

CLI 启动后会执行一次不访问 Dummy 的能力探测。K230 已安装 `cli_rpc.py` 时，所有
由友好命令生成的控制调用都会携带请求 ID；普通日志仅显示简短结果：

```text
[SYSTEM] ✓ movej 0 0 90 0 0 0：K230 已返回 True；动作是否完成需现场确认
```

`--log-level debug` 可显示发送、开始处理和完整返回值；原始帧也保存在
`calibration_data/cli_events.log`。请求结束前，CLI 会拒绝发送第二条命令，避免多条运动指令在 REPL 中排队。超时后
仍保持锁定，因为 K230 或机械臂可能还在执行；应先观察设备，再使用 `repl cancel`
或重新连接。原始 `py` 命令不进入结构化包装。旧 K230 未安装 `cli_rpc.py` 时会明确
提示并自动使用原兼容模式，不影响只读检查。

`RETURNED` 只表示 K230 函数已经返回。Fibre ACK 证明 Dummy 收到了匹配请求，
但当前协议没有独立的通用“机械臂已到位”端点，因此 CLI 不会把 ACK 或 `True`
解释为物理运动完成。

实现文件：

```text
cli/logger.py       日志分类、ANSI 颜色和纯文本降级
cli/terminal.py     光标控制、异步日志重绘、输入编辑与历史
cli/command_spec.py 命令、参数、风险和前置条件的数据模型
cli/command_registry.py
                     统一命令目录、分类帮助和上下文补全
cli/command.py      参数校验、命令执行映射及注册表兼容入口
cli/events.py       稳定心跳合并和状态变化即时显示策略
cli/history.py      UTF-8 命令历史读取与原子保存
cli/k230_protocol.py
                    K230 结构化请求包装与 JSON 响应解析
cli/session.py      请求 ID、阶段、超时和防排队状态跟踪
cli/main.py         串口后台线程、断线处理和 CLI 生命周期
dummy_cli.py        Windows/Linux 通用启动入口
tests/test_cli.py   颜色、重绘、注册表、帮助、解析、分帧和断线离线测试
```

完整接口已集成，但默认锁定。只读命令不需要解锁：

```python
dc.device_info()                  # 序列号、主控温度、电压
dc.joint_angles()                 # 刷新并读取 1～6 轴角度（度）
dc.joint(1).angle(True)           # 单轴角度；1～6，0 表示 joint_all
dc.joint(1).get_temperature()     # 单轴温度
```

电脑端 CLI 可直接使用相同功能：

```text
info
angles
joint 1 angle refresh
joint 1 temperature
```

真实运动前先清空机械臂周围空间，再临时解锁：

```python
dc.arm_motion("I_UNDERSTAND_MOTION", 300)
dc.set_joint_speed(20)            # 0 < speed <= 100，固件按度/秒处理
dc.set_joint_acc(30)              # 0～100 %
dc.robot_enable(True)
ok = dc.move_j(0, 0, 90, 0, 0, 0)  # 六轴单位均为度
ok = dc.move_l(x, y, z, a, b, c)    # XYZ=mm，ABC=度
dc.homing()
dc.resting()
dc.hand().set_angle(15)           # Dummy CAN手爪端点；本机实际夹爪不使用它
dc.emergency_stop()               # 无需解锁；全关节失能并重新锁定
```

对应的电脑端 CLI 命令：

```text
motion unlock 300
robot speed 20
robot accel 30
robot current-limit 1.5          # 六轴统一设置；连接时已自动设为1.5A
robot enable
movej 0 0 90 0 0 0
movel 100 20 200 0 90 0
hand enable                       # 只初始化，不移动
hand status
hand close                        # 1100us，空载开口估算约10mm
hand open                         # 30°，2000us
hand angle 15
emergency-stop
```

只部署夹爪 CLI 适配模块时可使用：

```powershell
py tools/upload_canmv_files.py --port COM11 --gripper-only
```

该局部热更新不会停止 Dummy 控制器、不会停止视觉线程，也不会开合夹爪。

协议校验通过后、控制器进入 `READY` 前，会逐一调用 J1～J6 的
`set_current_limit(1.5)`，所以首次连接与每次 USB 重连都会把六个关节恢复到
统一的 1.5A 上限。该初始化不使能电机，也不发送位置、速度或夹爪命令；任一轴
设置失败时控制器不会进入 `READY`。`dc.status()` 会返回
`joint_current_limits_a`。需要人工调整时先解锁运动与维护接口，再执行
`dc.all_joint_current_limit(value)` 或 CLI 的 `robot current-limit value`。

提高电流上限后，旧的 J2 停滞检测、J3 先动、重发原目标和恢复白名单已经全部
移除。`dc.move_j()` 现在直接调用固件 MoveJ；`dc.homing()` 与 `dc.resting()`
直接调用固件同名端点，不会在后台插入额外关节动作。Fibre ACK 仍只表示命令
被接收；需要物理到位判断的抓取与退避流程继续读取真实关节反馈，并保留超时、
无进展和碰撞安全门。

### 近板自动退避（2026-10-03，电脑端实现，真机未验收）

`tools/calibration/plan_gripper_retreat.py` 只做离线IK：保持起点的J2/J4/J6，
通过J1/J3/J5联合抬升。J6采用操作者认可的反馈角度，不硬改数值0度；J5不再
固定0度。规划默认抬升40mm、单段不超过0.5度，未通过安全门的计划不可执行。

`canmv/retreat_safety.py` 检查段内扫掠、板面、方块与左右夹指/夹爪体/相机的
OBB包络，并为采样间隙增加保守运动界。包络尺寸、不确定度、工作空间确认缺失
时拒绝执行；中心点高度正确不能替代碰撞检查。实测输入模板在
`calibration_data/gripper_tcp/retreat_collision_profile.template.json`，保持
`measured=false`直到实测完成；不从单张照片臆测尺寸或清空未确认的安全门。

`canmv/retreat_runner.py` 需要显式确认，先重算几何安全门、检查实时起点和
脱机标记，然后以1度/秒、3%加速度执行低速MoveJ小段。ACK不代表到位，必须
连续3次反馈稳定；J2/J4/J6漂移超过0.25度、段内1.4秒无进展或4秒超时，均
请求保持最新姿态并撤销授权，不失能、不闭合夹爪、不自动回resting。
此入口有独立反馈保护，使用受安全授权约束的普通MoveJ；控制器不会额外插入
其他关节动作。导入这些模块不动作，默认启动/脱机入口没有调用它们。

保存的ID7姿态仅供离线预览。操作者手动回到resting或重启后必须重新采集起点；
不能直接重放旧路径。新控制器与退避模块尚未热部署，不能把离线测试通过当成
板端已启用或实物碰撞验收通过。

离线回归（无串口、无机械臂动作）：

```powershell
python -m unittest discover -s tests -p test_safe_retreat.py -v
python tests/test_canmv_controller.py
python tests/safety_scan.py
```

### K230 脱机动作顺序测试

`canmv/offline_motion_test.py` 会部署为 `/sdcard/offline_motion_test.py`。它不会
被安全启动入口自动执行；确认机械臂周围无障碍物后，在 CanMV REPL 中显式运行：

```python
import offline_motion_test as test
test.run()
```

测试顺序为：RGB mode 5（蓝色）→ 临时解锁运动 → 速度 10°/s →
`MoveJ(-170, -4, 38, -165, 58, 0)` → 至少预留 15 秒（当前实现预留 20 秒）→
同步 `resting()` → RGB mode 4（绿色）保持 5 秒 → RGB mode 3（红色）→
速度 60°/s → 再次 `MoveJ(-170, -4, 38, -165, 58, 0)` 并等待 5 秒 →
再次设置速度 60°/s → `MoveJ(0, -73, 180, 0, 0, 0)` 并等待 5 秒 →
RGB mode 4，最终灯环保持绿色。
蓝灯阶段会先在 CanMV 主调用线程完成相机初始化和曝光预热，再启动后台识别循环和
机械臂动作；中间绿灯不释放相机，红灯阶段只做非阻塞运行确认，最终绿灯提交非阻塞
停止请求。这样规避 CanMV v1.8 从后台线程初始化相机时首帧卡死的问题，同时保证
识别循环不会卡住后续 MoveJ。视觉故障只记录告警，不中断机械臂动作流程。
MoveJ 的 ACK 只表示命令已接收，不能作为机械臂已经到位的证明，因此必须保留
相应的物理运动时间。
脚本结束或异常时都会撤销运动授权。

脱机线程等待 Dummy `READY` 的上限为 10 分钟，并每 30 秒打印一次当前状态。
这覆盖约 5 分 10 秒的完整协议校验，避免第 20 次周期性完整校验时沿用旧的
120 秒等待上限而提前退出。快速缓存校验正常时仍会在约 8～22 秒内继续执行。

如果需要部署后不接电脑、每次只接电源自动执行一次，可在上传时显式写入持久
启用文件：

```powershell
py tools/upload_canmv_files.py --port COM11 --arm-offline-test
```

该选项会把持久的 `/sdcard/offline_motion_test.enable` 写入 K230。每次上电时
`boot.py` 检测到该文件后，都会在 Dummy READY 后后台运行一次测试，完成后写入
`.done`，失败写入 `.failed`。若要停止后续上电自动动作，可在连接电脑时执行：

```powershell
py tools/upload_canmv_files.py --port COM11 --disable-offline-test
```

未使用 `--arm-offline-test` 时，启动流程仍只监测 Dummy，不发送任何 RGB 或机械臂
命令。

下列维护入口虽然已经集成，但会改零点、参数或直接驱动电机，必须二次解锁：

```python
dc.arm_motion("I_UNDERSTAND_MOTION", 300)
dc.arm_maintenance("I_ACCEPT_MAINTENANCE", 120)
dc.joint(1).set_current_limit(1.5)
dc.joint(1).set_dce_kp(1000)
dc.tuning().set_tuning_freq_amp(1.0, 5.0)
dc.disarm()
```

电脑端先依次执行 `motion unlock 300`、`maintenance unlock 120`，再使用
`joint 0..6 ...`、`tuning ...`、`robot calibrate-home` 或 `robot reboot`。
输入 `help maintenance` 可以查看完整维护命令。关节号 `0` 对应固件中的
`joint_all`，`1～6` 对应单个关节。

可执行 `dc.help()` 查看总入口，或执行 `dc.help('robot')`、`dc.help('joint')`、
`dc.help('maintenance')` 查看分组。`dc.robot()` 仍返回完整对象；在完成单项风险
评审前不要在真机调用重启、校准、写零点、擦配置、直接电流或调参方法。

预期的精简日志示例：

```text
[00:00:00.000][BOOT][INFO] K230 控制器启动，版本=2.2.0
[00:00:00.001][STATE][INFO] BOOTING -> WAIT_USB | 启动中 -> 等待 USB
[00:00:01.320][USB][INFO] 检测到设备节点 /dev/dummyusb0
[00:00:01.321][STATE][INFO] WAIT_USB -> ENUMERATING | 等待 USB -> 枚举中
[00:00:01.450][STATE][INFO] ENUMERATING -> OPENING | 枚举中 -> 打开设备
[00:00:02.000][STATE][INFO] OPENING -> VERIFYING | 打开设备 -> 校验协议
[00:00:01.027][PROTO][INFO] 发现可信缓存，执行快速校验（快速启动计数=1/20）
[00:00:08.449][PROTO][OK] 快速校验通过，设备序列号=54259202667571
[00:00:08.457][STATE][INFO] VERIFYING -> READY | 校验协议 -> 就绪
[00:00:08.464][PROTO][OK] Fibre 全接口就绪，方式=快速缓存校验，端点=336，CRC=0xD9E9
[00:00:13.020][STATUS][OK] K230运行 | Dummy在线 | READY(就绪) | ACK正常 | RGB未知 | 模式未知 | 计数1/1/0
```

## 视觉识别集成入口

现有 `K230\_Color_Blocks` 的五色检测代码被直接复用，部署时分别写入
`/sdcard/config.py`、`color_detect.py`、`pca9685.py`、`gripper.py` 和
`vision_main.py`，非阻塞服务写入 `/sdcard/vision_service.py`。安全启动入口仍是
控制器自己的 `/sdcard/main.py`，不会被覆盖，也不会自动启动视觉。

在电脑端 CLI 确认 Dummy 已经 `READY` 后，由用户主动运行：

```text
vision start
```

该命令立即返回，视觉在后台经历 `STARTING -> RUNNING`；可以继续使用 CLI：

```text
vision status
status
vision stop
```

`vision stop` 在帧边界请求退出，并等待传感器、显示和 MediaManager 完成清理；
不再依赖向前台循环注入 `Ctrl+C`。视觉入口不会打开、关闭或释放夹爪，只启动
相机。USB 控制器继续在后台进行连接监测；
稳定目标交给 `vision_bridge.py`，默认从五色目标中选择最接近 `400x240` 画面中心
的一个。桥接会以约 1.5 秒间隔只读刷新当前关节角，用已验收的 Eye-in-Hand
外参把目标中心像素投到固定标定板平面，并输出：

```text
[00:08:12.340][VISION][INFO] 桥接已就绪 target_color=ANY
[00:08:13.100][TARGET][INFO] 已锁定 color=RED id=2 pixel=(203,117) area=940 confidence=0.87
[00:08:13.200][TARGET][INFO] 只读坐标 Board=(91.0,110.0,0.0)mm 区域=已验证 动作=关闭
[00:08:15.000][VISION][INFO] fps=22.4 stable=2 selected=RED#2@203,117 dummy=READY actuation=disabled
```

若服务异常，`vision status` 会显示 `FAULT` 和最近错误。兼容的前台
`import vision_main; vision_main.main()` 入口仍然保留，但日常调试应使用
`vision start/stop/status`。要只追踪某一种颜色，可在
`K230\_Color_Blocks\config.py` 中设置：

```python
INTEGRATION_TARGET_COLOR = "RED"
```

`vision status` 的 `target.geometry` 同时包含 `board_surface_mm`、`base_mm`、
`inside_board`、`inside_validated_region` 和仅供预览的
`reference_command_board_mm`。像素射线、当前前五轴 FK、`T_wrist_camera`、
`T_base_board` 以及板面实物补偿已经连通；坐标更新只走 `RISK_READ` 接口，视觉桥
仍强制保持 `actuation=disabled`。当前结果是“目标中心射线与板面”的交点，尚未从
图像估计物体高度；下一阶段需完成低速单点坐标复核、抓取高度和抓取状态机，之后
才能把结果接到 MoveJ/MoveL。

2026-09-29 已完成一次真机只读投影验证：在当前姿态拍摄独立同步照片，以 6 个
AprilTag 的 24 个已知角点为真值，像素到 Board XY 的 RMS 为 `4.232 mm`、最大为
`6.038 mm`，结果通过并保存至
`calibration_data/results/runtime_projection_validation.json`。验证期间运动/维护授权
均为锁定，视觉动作保持关闭。

随后旧视觉配置曾自动张开夹爪并导致标定指针掉落。该自动动作已永久关闭并部署。
2026-10-04 当前指针重新完成无关节零位补偿的六姿态同点拟合，活动 TCP 为
`[21.60519, -1.568501, 177.4692] mm`，保存在
`calibration_data/results/tool_tip_tcp_active.json`。六个训练姿态均经操作者确认仍对准
同一凹点；操作者因时间限制明确豁免额外独立复核，因此配置中标记为
`waived_by_user`，不能表述为“已独立验证”。旧活动文件已单独归档。

### 六姿态固定点 TCP 自动标定向导

电脑端 CLI 已集成 `tcp-cal`。这里的“六点”是指**同一个固定凹点上的六个不同
末端姿态**，不是六个空间位置。K230 会自动等待关节稳定、连续采样三次、检查
重复姿态，并在第六次采集后自动拟合完整三维 TCP 偏移 `[x, y, z]`。

```text
tcp-cal start 170.5       # 新建会话；170.5mm 为末端到作用中心的名义长度
tcp-cal capture           # 当前尖端已对准同一凹点后，记录下一姿态
tcp-cal status            # 查看采集进度
tcp-cal length 170.0      # 调整名义长度；已采集姿态不会丢失
tcp-cal capture 3         # 重录第3姿态
tcp-cal drop 3            # 删除第3姿态
tcp-cal solve             # 六姿态齐全时手动重新求解
tcp-cal result            # 查看最近结果
tcp-cal abort             # 中止并保留板载记录
tcp-cal restart 170.5     # 明确废弃当前进度并重新开始
```

每个姿态的操作顺序固定为：尖端离开凹点 → 改变末端方向 → 人工重新对准同一凹点
→ `tcp-cal capture`。模块不会自动运动、使能/失能电机或开合夹爪，避免接触状态下
枢轴运动造成指针滑移。拟合会检查姿态跨度、矩阵条件数、RMS、最大残差，以及拟合
长度与 `tcp-cal length` 设定值的差异；任一质量门不通过都会标记 `REJECT`。

板载会话和结果分别保存在 `/sdcard/tcp_calibration_session.json` 与
`/sdcard/tcp_calibration_result.json`。结果不会自动写入 Dummy 电机 EEPROM，也
不会静默替换抓取程序的活动 TCP；只有质量验收通过后才能显式导入坐标转换层。

如果六姿态物理上确实对准同一点，但标称运动学残差仍过大，可建立一个**不激活**
的实机关节零位补偿候选：

```text
tcp-cal compensate <J2补偿> <J3补偿> <J4补偿> <J5补偿> [名义长度]
tcp-cal candidate          # 查看候选和验证进度
tcp-cal verify             # 在同一凹点用一个未参与拟合的新姿态独立验证
tcp-cal verify-reset       # 清空验证样本，保留候选
```

候选单独保存在 `/sdcard/tcp_calibration_candidate.json`。至少三个新姿态且验证
`RMS <= 2 mm`、最大误差 `<= 3 mm` 才会标记为已独立验证；即使通过，也不会自动
写入机械臂固件或全局运动学，必须经过后续运动验证后显式启用。

当前活动结果没有使用关节零位补偿；旧补偿候选已按用户要求标记为停用。活动结果
由用户显式豁免独立复核后导入指针坐标转换，未写入电机 EEPROM，也未修改现有视觉
手眼矩阵。

### 手眼标定点动示教（无需一直托住机械臂）

Dummy 官方固件没有完整动力学重力补偿。官方源码明确说明动力学仍未完成；现有
`set_current` 只是原始电流模式，`set_current_limit` 还会写入电机 EEPROM，不能
把二者直接当作安全的拖动示教。工程保留只读示教状态和关节角接口，但真机验证
发现 MoveL 坐标方向与当前标定约定不一致，自动点动已禁用。

在电脑 CLI 中执行：

```text
motion unlock 1800
robot enable
teach start
teach angles
teach status
teach close
```

`teach start/status/angles/close` 不运动。真机验证发现 Dummy MoveL 与当前标定
坐标约定不一致，`teach jog` 已安全禁用并会直接拒绝，不会发送运动请求。当前
触点标定采用失能后人工摆位、当前位置保持和只读关节角记录；触点使用
`tools/calibration/record_touch_point.py` 写入电脑端标定数据。

该功能的准确名称是“标定点动示教”，不是重力补偿。真正重力补偿需要在 Dummy
实时控制器中加入动力学模型，并实测电机力矩常数、摩擦和当前夹具负载；在这些
参数完成辨识前，禁止用猜测电流支撑机械臂。

部分 CanMV v1.8 镜像没有 FreeType 字体后端。视觉程序检测到该情况时会打印一次
`text overlay disabled`，自动关闭文字 OSD，但保留相机采集、彩色框/中心十字、
稳定跟踪和 COM11 目标日志，不会因显示字体错误退出。

## 相机内参标定入口（当前不控制机械臂）

PC 端已经提供 AprilTag 36h11 标定板生成器和 OpenCV 内参求解器；K230 端
`calibration_capture.py` 只启动正式视觉相同的 `400x240`、RGB565、180 度翻转
相机通道，不导入 Dummy 控制器，也不初始化 PCA9685 夹爪。

标定板位于：

```text
calibration_data/board/apriltag_36h11_5x6_a4.svg   # 正式打印文件
calibration_data/board/apriltag_36h11_5x6_a4.png   # 预览
calibration_data/board/apriltag_36h11_5x6_a4.json  # 精确尺寸和摘要
```

打印 SVG 时选择 100%，关闭“适应页面”；打印后必须测量底部 100 mm 标尺和
30 mm 标签黑框。尺寸不正确时禁止用于标定。

部署最新 Python 文件后，先确认普通视觉已经停止，再通过电脑端 CLI 显式执行：

```text
py import calibration_capture as cc
py cc.start()
py cc.capture("intrinsics")
py cc.status()
py cc.stop()
```

每次改变标定板位置和倾角后只调用一次 `cc.capture("intrinsics")`，建议采集
15～25 张。图片保存在 `/sdcard/calibration_frames`。采集过程中不需要连接或使能
Dummy；不要同时运行 `vision start`，两个入口不能同时占用相机。

把图片复制到电脑 `calibration_data/intrinsics` 后执行：

```powershell
py tools/calibration/calibrate_intrinsics.py `
  --images calibration_data/intrinsics `
  --board calibration_data/board/apriltag_36h11_5x6_a4.json `
  --output calibration_data/results/camera_intrinsics.json `
  --debug-dir calibration_data/results/detections
```

该步骤只得到相机内参，还没有得到腕部相机固定外参 `T_wrist_camera`，因此仍然不能
启动视觉抓取。本机相机安装在机械臂末端，必须使用
[`calibration_data/README.md`](calibration_data/README.md) 中的 Eye-in-Hand 多姿态
流程，禁止使用固定的 `T_base_camera`。

2026-09-26 已完成真机视觉集成验证：PCA9685 以 `1500us` 张开夹爪，
`ov5647_csi2` 成功启动；视觉循环运行约 357 帧、约 16 FPS，稳定识别 RED、BLUE、
YELLOW、GREEN，日志选中 `GREEN#3@231,173`，Dummy 保持 `READY`，USB 请求
`831 -> 837` 全部成功。当时使用的是旧前台入口；本次新增的后台启停服务已完成
离线生命周期、故障、清理请求和安全扫描，仍需在真机上验证相机线程初始化与停止。

现有 `CanMV_K230_V3P0_dummy_dev0_host_uart3_fops_fix_nncase_v2.11.0.img` 是完成
真机 RGB 验证时的固件基线。2026-09-26 已通过 UART3 COM11 部署长期控制器并完成
真实 K230 + Dummy 连续测试：descriptor 长度 `22501`、CRC `0xD9E9`，控制器进入
`READY`；最近验证记录为 `807` 次请求全部成功、失败数为 `0`。视觉集成采用
Python 文件增量部署，不需要重新烧录整机镜像。

2026-09-27 已完成协议可信缓存真机验证。首次完整复核用时约 `5分10秒`，请求
`753/753/0`，随后写入绑定设备序列号的缓存；旧 62 字节指纹迁移启动用时
`21.6秒`、请求 `50/50/0`；最终 v2 快速路径从开机到 `READY` 用时 `8.46秒`，
请求 `18/18/0`。全程仅读取 endpoint 0 和 endpoint 1，未发送 RGB、夹爪或机械臂
控制命令。

## 推荐方案的固件集成与构建结果

已在现有 Ubuntu 22.04 虚拟机中完成以下流程：

- 使用官方 `canmv_v1.8.xml` 固定清单同步源码，CanMV 标签为 `v1.8`；
- 使用目标板配置 `k230_canmv_v3p0_defconfig`；
- 安装并验证 RT-Smart GCC 12.0.1 与 Linux GCC 10.2.0 工具链；
- 集成 `usbh_dummy_fibre.c`、V3.0 控制器修正和 devfs `fops` 注册顺序修复后执行
  `make -j8`，构建返回码为 0；
- 生成配置确认只有 `ENABLE_CHERRY_USB_HOST`，且
  `CHERRY_USB_HOST_USING_DEV0`/`CHERRY_USB_HOST_USING_DEV=0`；
- 生成配置确认 USB REPL 关闭，`CONFIG_CANMV_REPL_UART_ID=3`；
- 构建日志中确认生成 `usbh_dummy_fibre.o`；
- 最终 `rtthread.elf` 和 `rtthread.bin` 均保留 `g_dummy_class_info`、
  `dummy_fibre` 和 `/dev/dummyusb%u`。
- 安装构建脚本所需的 `gmssl 3.2.2`、`pycryptodomex 3.23.0` 和
  `pycryptodome 3.23.0`；
- 完整镜像的 app VFAT 分区已逐文件验证 `boot.py`、`dummy_fibre.py`、
  `rgb_test.py` 的 SHA-256，并确认不存在预置 arm 文件。

虚拟机中的源码根目录为：

```text
/opt/k230build/canmv-v1.8
```

第一版历史产物如下。它把 Host 绑定在 `dev1`，只保留用于问题复盘，**不得用于
下一轮 Dummy 测试**：

```text
firmware/CanMV_K230_V3P0_micropython_local_nncase_v2.11.0.img.gz
  306361413 bytes
  SHA-256 74686856760973f759972c2b3f5dca963ef663bc5355455b8364c6adcdce17b1

firmware/CanMV_K230_V3P0_micropython_local_nncase_v2.11.0_ota.kdimg.gz
  8502861 bytes
  SHA-256 9e6b4b783d3c595790809851bf75286b5004253ab13d10413b3f15295b692b41

firmware/CanMV_K230_V3P0_micropython_local_nncase_v2.11.0.img
  650117120 bytes
  SHA-256 7d43d52821dbbef1f9a9a522aea1b33353370942530ed9b4d66461428fa21e30
```

2026-09-25 生成的 dev0 枚举验证镜像如下。它能发现 Dummy，但字符设备的
`fops` 在 `rt_device_register()` 前赋值，随后被内核清空；打开设备会在
`rt_device_open()` 空指针崩溃，**不得继续用于测试**：

```text
firmware/CanMV_K230_V3P0_dummy_dev0_host_uart3_nncase_v2.11.0.img
  650117120 bytes
  SHA-256 1f28a7821c984fa374a5cd39152248caf09e02ff2c350077dda3a410a46d5c79
```

2026-09-26 修复 `fops` 注册顺序后的正式镜像为：

```text
firmware/CanMV_K230_V3P0_dummy_dev0_host_uart3_fops_fix_nncase_v2.11.0.img
  650117120 bytes
  SHA-256 7479370aa4e02647ac0efc0bc6f8d269734ba90a08473391eca58cce894de2c8
```

其 app VFAT 根目录只包含 `revision.txt` 和以下三个脚本：

```text
boot.py          3201 bytes  SHA-256 f3270cf487371c6a86aa3842aaccd4e4d7762b51f43b90326bf6c79038136a37
dummy_fibre.py   8834 bytes  SHA-256 f28ebb5a91211abd8567e5e7cf606237159927e96e658c907f4dbf769b752254
rgb_test.py      2444 bytes  SHA-256 c9205d009b559288e0041bc5f080b8abab50b0e73c49f7e8c136a6703baa718f
```

板级目录使用 `boards/k230_canmv_v3p0/genimage-sdcard.cfg`，因此通过 USB Boot
烧录完整 `.img` 时，K230BurningTool 的目标介质必须选择 `SDCARD`。已下载官方
Windows x86_64 便携版 K230BurningTool v2.2.5，其发布压缩包 SHA-256 为：

```text
0f6ad7303656a805edbaa4d305ee0d5f3874e6737d66d7adc1d14144658d8716
```

烧录前必须确认 Windows 识别到 `K230 USB Boot Device`（VID `29F1`、PID
`0230`）。`VID 1209`、`PID 0D32` 是 Dummy/REF，不得作为 K230 烧录目标。

2026-09-24 已完成第一版固件的烧录与启动验证：

- 使用 `k230_flash_cli.exe`，目标介质明确为 `SDCARD`；
- 烧录前 SHA-256 复核通过，且只检测到一台 `29F1:0230`；
- 完整镜像写入进度到达 100%，工具返回码为 0；
- 自动复位后重新枚举为 CanMV `1209:ABD1`，BootROM 设备消失；
- 板端报告 `CanMV v1.8-0-gc2d1f5c`、日期 `2026-09-23`、目标板
  `k230_canmv_v3p0`，与本次构建一致；
- `/sdcard/dummy_fibre.py`：8834 bytes，SHA-256
  `f28ebb5a91211abd8567e5e7cf606237159927e96e658c907f4dbf769b752254`；
- `/sdcard/rgb_test.py`：2444 bytes，SHA-256
  `c9205d009b559288e0041bc5f080b8abab50b0e73c49f7e8c136a6703baa718f`；
- 两个文件均由 K230 端重新计算摘要并匹配；板端默认 dry-run 运行成功，明确打印
  `[DRY-RUN] no USB device will be opened`。

随后两次换线测试均未生成 `/dev/dummyusb0`，一次性 consumed 标记也始终不存在，
因此可证明 K230 当时没有向 Dummy 发送任何真实 Fibre/RGB 指令。结合 V3.0 配置、
板载 RTL8152 和运行时 `/dev/u0`，最终定位为 Host 错绑 `dev1`；修正版已改用外部
OTG 对应的 `dev0`。

2026-09-26 首次 dev0 真机启动已成功枚举 Dummy 的 interface 2 并注册
`/dev/dummyusb0`。一次性 RGB 授权被安全消费后，程序在打印第一条 TX 前触发
`Load Access Fault`；`addr2line` 将 `0x1f5d5e` 精确定位到 `device.c:250` 的
`rt_device_open()`。RT-Smart 的 `rt_device_register()` 会清空 `device.fops`，原驱动
却在调用它之前安装 `g_dummy_file_ops`，导致 devfs 回退并解引用空的 `device.ops`。
现已将 `fops` 安装移动到注册成功之后，并增加离线回归检查。该轮没有出现任何
`TX HEX`，看门狗重启后日志为 `[SAFE] RGB one-shot is not armed; no command sent`，
因此没有向 Dummy 发送 Fibre/RGB 指令。

文件名中的 `local` 表示 RT-Smart 工作树包含本项目的自定义 USB 驱动，不表示
源码来自主线；固定 manifest、CanMV `v1.8` 标签和全部官方组件提交已单独核验。

复现集成和构建所用的核心命令如下：

在准备好的源码根目录中，驱动集成位置为：

```sh
cp /path/to/K230_Dummy_USB/rt-smart/usbh_dummy_fibre.c \
  src/rtsmart/rtsmart/kernel/bsp/maix3/components/canmv_usb/

cd src/rtsmart/rtsmart
git apply /path/to/K230_Dummy_USB/rt-smart/SConscript.patch
cd ../../..

export PATH=/opt/k230build/bin:$PATH
make k230_canmv_v3p0_defconfig
make -j8
```

源码下载、驱动集成、控制器修正、完整 SD 卡镜像构建和离线验收均已完成。正式
`fops` 修正版已经烧录并完成真机验证：K230 读取到 22501 字节 descriptor，动态
CRC 为 `0xD9E9`，305–308 的 RGB 写入全部收到匹配 ACK，实际灯效也发生变化。
旧 OTA 镜像只对应第一版配置，不用于后续测试。

自定义固件启动并枚举 Dummy 后，RT-Smart 日志应出现：

```text
[USB] registered /dev/dummyusb0
```

修正版镜像已经在 `/sdcard` 预置：

```text
canmv/dummy_fibre.py
canmv/rgb_test.py
```

无参数运行 `rgb_test.py` 仍是 dry-run，不依赖 `/dev/dummyusb0`，也不会打开 USB。
烧录修正版后，VS Code CanMV 插件不能再经外部 OTG USB CDC 连接；应选择由 POWER
Type-C/CH342 暴露的 UART3 COM 通道。

## 修正版安全烧录与换线顺序

修正版将外部 OTG 改成 Host。为避免固件启动后出现 K230 Host 与电脑 Host 对接、
或两端 VBUS 冲突，烧录必须按以下顺序：

1. 先确认 POWER Type-C 能独立供电；若要保留日志，必须使用支持数据的线并确认
   Windows 能看到 CH342 的串口通道。
2. OTG Type-C 连接电脑，将 K230 置于 `29F1:0230` BootROM 模式。
3. 使用正式修正版 `.img`、介质 `SDCARD` 烧录，**不传 `--auto-reboot`**。
4. 工具返回成功后保持 BootROM 状态，先从电脑拔掉 OTG 数据线。
5. 保持 POWER 口独立供电，再把 OTG 口经具备 Host 角色的 Type-C OTG 转接线连接
   Dummy；官方 Host 示例推荐 Type-C 转 Type-A OTG 适配器，直连 C-to-C 仍可能
   受角色识别/VBUS 影响。
6. 最后复位 K230；先只观察 UART3 日志和 `/dev/dummyusb0`，不要创建 arm 文件。
7. 每一轮必须再次收到用户原样回复“已经完成换线并可以测试”后，才允许创建
   `/sdcard/dummy_rgb_test.armed` 或手动调用真机入口。

## 旧双系统 SDK 的 Linux 备选方案

若明确接受把当前 v1.8 固件替换为本地旧双系统 SDK 镜像，可把 C 客户端运行在
小核 Linux。`usbfs` 后端不要求 rootfs 内存在 `libusb-1.0`：

```sh
make clean
make BACKEND=usbfs \
  CC="$K230_CC" \
  CPPFLAGS="--sysroot=$K230_SYSROOT" \
  CFLAGS="-O2 -std=c11 -Wall -Wextra -Wpedantic" \
  LDFLAGS="--sysroot=$K230_SYSROOT"
```

`libusb` 后端仍可用 `BACKEND=libusb` 构建，但需要目标 sysroot 的 libusb 头文件
和库。这个方案会改变现有固件和日常 CanMV 工作流，因此不是默认路线。

## 真机入口——现在不要执行

完成自定义固件、独立供电、独立日志通道和人工换线检查后，才允许在 CanMV REPL
中显式调用真机入口：

```python
import rgb_test
rgb_test.main(["--execute-rgb-test", "RGB_ONLY_NO_MOTION"])
```

现在不要运行这条命令。必须等待用户原样回复：
“已经完成换线并可以测试”。

Dummy 固件中的 RGB 全灭分支可能不完整，因此“灯没有熄灭”不能单独判定通信
失败；验收以正确 ACK、实时 descriptor 校验和 mode `0～5` 的可见变化为主。
