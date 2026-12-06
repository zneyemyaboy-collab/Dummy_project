# 当前主工程目录说明

`K230_Dummy_USB` 是 K230 + Dummy V2 的当前主工程。运行入口、通信代码和测试都应
从这里查找，不再从外部参考仓库复制后直接运行。

| 目录 | 职责 |
|---|---|
| `cli` | Windows/Linux 电脑端彩色交互终端、命令解析和串口会话 |
| `canmv` | 上传到 K230 `/sdcard` 的长期控制器、安全包络与视觉桥 |
| `workbench` | 网页版数字孪生上位机、3D 视图与 Star Arm 102-LD 主动臂驱动 |
| `tools/servo` | 50 Hz 流式遥操作（`tele_stream.py`）、视觉伺服与模式切换 |
| `tools/imitation` | 双视角模仿学习（ACT V1/V2 采集、模型、云端训练与真机闭环部署） |
| `tools/calibration` | 相机内参、手眼标定与零点巡检脚本 |
| `tests` | 不访问真实硬件的协议、状态机、遥操作、模仿学习与安全扫描测试 |
| `urdf` | 导出自机械臂 CAD 的带惯量 URDF / 网格（供 ROS2 / 仿真使用） |
| `firmware` | 已构建的 K230 镜像与 STM32 REF 固件源码；不是日常 Python 修改入口 |
| `rt-smart` | CherryUSB Host 驱动及固件补丁 |
| `src` | 早期 C 版 RGB-only 协议工具，保留用于协议交叉验证 |
| `docs` | 工程结构、视觉伺服、具身路线与模仿学习实战文档 |
| `calibration_data` | 标定板、主手标定参数（`leader/`）与标定求解结果；私有配置不入库 |

具身智能、Eye-in-Hand 标定和自主抓取的分阶段路线见
[`EMBODIED_ROBOT_ROADMAP.md`](EMBODIED_ROBOT_ROADMAP.md)。

根目录仅保留三个入口：

- `dummy_cli.py`：电脑端 CLI。
- `Makefile`：离线验证和 C 工具构建。
- `README.md`：完整硬件、通信、部署和测试记录。

## 修改位置约定

- Dummy Fibre 或机器人控制：先改 `canmv`，再补 `tests`。
- PC 命令与显示：改 `cli`，不得绕过 `canmv/dummy_controller.py` 的安全门。
- 视觉检测源：位于相邻目录 `..\K230\_Color_Blocks`，上传脚本会将它和
  `canmv` 文件一起部署。
- 手眼标定运行时代码：后续加入 `canmv/calibration`。
- 电脑端 OpenCV 标定求解器：后续加入 `tools/calibration`。

不要提交或手工维护 `build`、`__pycache__`、`.pyc` 和临时串口日志；这些内容均可
由测试或 Python 自动重新生成。
