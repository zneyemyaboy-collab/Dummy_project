# 当前主工程目录说明

`K230_Dummy_USB` 是 K230 + Dummy V2 的当前主工程。运行入口、通信代码和测试都应
从这里查找，不再从外部参考仓库复制后直接运行。

| 目录 | 职责 |
|---|---|
| `cli` | Windows/Linux 电脑端彩色交互终端、命令解析和串口会话 |
| `canmv` | 上传到 K230 `/sdcard` 的长期控制器和视觉桥 |
| `tests` | 不访问真实硬件的协议、状态机、CLI、视觉和安全测试 |
| `tools` | 文件上传、固件准备和烧录辅助工具 |
| `firmware` | 已构建的 K230 镜像；不是日常 Python 修改入口 |
| `rt-smart` | CherryUSB Host 驱动及固件补丁 |
| `src` | 早期 C 版 RGB-only 协议工具，保留用于协议交叉验证 |
| `docs` | 工程结构、操作与后续标定文档 |
| `calibration_data` | 标定板、现场图片和求解结果；与运行源码分离 |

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
