# Dummy 主控（REF，STM32F405）固件：本工程维护版

来源：`dummy-auk/dummy-auk/firmware/dummy-ref-core-fw`，2026-10-23 复制到这里，此后在这里修改，原目录保持只读。

为什么选 dummy-auk 版：它的 `Robot/`、`UserApp/` 与任同学版（`1.Dummy V2任同学整理/.../dummy-ref-core-fw`）
一致，但 `Core/` 是 2023 年用 CubeMX 重新生成的（RGB 灯改为 TIM2 PWM + DMA1_Stream6 等）。实物固件用的是这套底层，
用任同学版的 2021 年底层编出来，`MX_DMA_Init`、`MX_TIM2_Init` 等函数对不上。

> **10-24 起这里的源码 = 基线版 + 流式伺服（阶段 1）**，改动清单、端点表与核对结果见
> `K230_Dummy_USB/docs/FIRMWARE_STREAMING_SERVO_DESIGN.md` §10。只想要基线版时用
> `DummyShare/Core-STM32F4-fw_baseline_20261023.bin`（= 当时的 `build/RwD` 产物，MD5 `f44eeb09…730d`），不要重新编 `build/RwD`。
> 流式版构建目录是 `build/STM`；电脑端单元测试见 `host_tests/test_stream_controller.cpp` 文件头。
> **刷流式版之前必须先给 K230 部署能识别两套协议描述的代码**（流式版描述 CRC 不同，旧 K230 代码连不上）。

## 开机 I2C 总线恢复（10-24，未刷）

10-24 刷流式版时，OpenOCD 暂停 CPU 正好打断了一次 I2C1 读：MPU6050 一直拉低 SDA，新固件 `Main()` 卡在
`do { mpu6050.Init(); } while (!testConnection())`，控制循环、OLED、灯环、200 Hz 定时器都没启动，而 USB 照常工作
（K230 能连、`move_j` 被接受却不执行）。当时用 `DummyShare/i2c_recover.sh` 经 ST-Link 恢复。

现在固件开机自己做：`Core/Src/main.c` 的 `USER CODE SysInit`（`SystemClock_Config()` 之后、所有外设初始化之前）调用
`I2cBusRecoverBoot()`，对 IMU（I2C1，PB6/PB7）和 OLED（PB10/PB11）两条总线做 Bus clear：引脚临时改开漏输出，
SCL 打满 9 个时钟（SDA 仍低最多打到 18 个），发 STOP；没放开再来一轮。半周期 5 µs，用 DWT 计时，两条总线合计不到 1 ms。

| 文件 | 内容 |
|---|---|
| `Bsp/utils/i2c_recover/i2c_bus_recover.c/.h` | 纯逻辑，引脚操作经回调注入 |
| `Bsp/utils/i2c_recover/i2c_bus_recover_stm32.c/.h` | STM32 引脚适配、开机入口、结果记录 `i2cBootRecover[2]` |
| `host_tests/test_i2c_bus_recover.cpp` | 模拟开漏总线与被打断在各个位置的从机（发送 / 接收、各位、SCL 初始高低、两从机共线、SDA/SCL 硬件卡死）：965 项检查全过；故意改坏（只打一轮 / 不打满 9 个）分别失败 7 / 34 项 |

编译核对（GCC 12.3.1 RelWithDebInfo，`build/STM`）：336032 字节、MD5 `5a6b44a9…1921`，比流式版大 744 字节；与已刷的流式版逐函数比对，
214 个一致，不同的只有 `main` 与新增函数（`USBD_StdDevReq` 指令相同，只是内嵌跳转表里的绝对地址随代码后移，比对工具误报）。

刷入后核对：`mdw 0x200013ec 2` 读 `i2cBootRecover`（每条总线 4 字节：开始时 SDA 低、开始时 SCL 低、打的时钟数、结束已放开；
小端，第一个字是 IMU）。正常开机应为 `0x01090000` 左右（未卡住、9 个时钟、已放开）。
**注意：这版固件全局变量整体后移，线程句柄在 `0x200035b0～0x200035bc`**（流式版是 `0x200035a0～0x200035ac`），诊断脚本要换地址；以 map 文件为准。

## 流式保护：J6 偏差单独放宽（10-24 晚；10-24 20:47 已刷入，`Verified OK`，回归通过）

`Robot/instances/stream_controller.{h,cpp}`：参考与实测偏差上限 J1～J5 仍是 8°（`trackingLimit`），J6 单独 40°
（`trackingLimitJ6`）；上报给 K230 的跟踪偏差只取 J1～J5。原因：J6 直驱（减速比 1）、只转夹爪，J1 / J5 快速动作时
被甩开 9～24°，10-24 下午模式 B 18 次里 7 次保护停机全是它。主机测试 `host_tests/test_stream_controller.cpp`
2970 项通过（新增 J6 甩开 24° 不停、41° 停、J5 8.5° 照停）。与板上 sbrkfix 版比，函数级只有 `Controller::Tick` 变
（+38 B）。镜像 `build/SBK` → `DummyShare/Core-STM32F4-fw_stream_j6_20261024.bin`（336096 B，MD5 d00f8519…）。
K230 端配套：`track_servo.TRACK_DEFAULTS["free_j6"] = False`（J6 按起点角保持）；旧固件下两种设置都会停机。
实机（模式 B 刷后 7 次）：J6 甩到 10.8°、26.6° 不再停机；有一次 J6 在 0.5 s 内被拖到 −52° 仍按 40° 停机，
J6 保持力不足本身没有解决（见 `docs/VISION_SERVO_DUAL_MODE.md` §5.13）。

## 夹爪 V3：7 号节点改成 Motor-42 驱动板（11-13，已编译，未刷）

新夹爪是 42 步进 + 和 J1～J3 同款的 Motor-42 闭环驱动板，挂在 CAN 上做 7 号节点（设计在仓库外的
`gripper_v3_design/`）。原来的 `DummyHand` 按稚晖君原版夹爪板的协议发 `0x381` / `0x382`，到 Motor-42 板上分别是
“使能”和“编码器校准”；`can_protocol.cpp` 拿节点号直接当 `motorJ[]` 下标，7 号回包会越界；
`CalibrateHomeOffset()` 广播设零点会把夹爪零点也改掉。三处都已改：

| 文件 | 改动 |
|---|---|
| `Robot/instances/hand_v3_link.h`（新） | 纯逻辑：回包分发、开口 ↔ 圈数、限幅、拒收 NaN（按位判断，`-Ofast` 下也有效）、配置帧、轮询节拍 |
| `Robot/actuators/stepper_gripper/stepper_gripper_protocol.h`（新） | 组帧，与 `gripper_v3_design/firmware/` 同名文件逐字节相同 |
| `Robot/instances/dummy_robot.h / .cpp` | `DummyHand` 重写；设零点改为逐关节；整臂使能前先给夹爪限流、关堵转保护 |
| `UserApp/protocols/can_protocol.cpp` | 回包分发：7 号给夹爪，0～6 照旧，其余丢掉 |
| `UserApp/main.cpp` | 控制线程每拍 `hand->Tick()`，位置、电流各 50 Hz 轮询 |
| `UserApp/protocols/ascii_protocol.cpp` | USB 口 `#HAND_GET` / `#HAND_MOVE <mm> [mm/s]` / `#HAND_CURRENT <A>` / `#HAND_ENABLE <0/1>` / `#HAND_SET_ZERO` |
| `host_tests/test_hand_v3.cpp`（新） | 1186 项，`-O1`、`-Ofast` 都通过；编译方法见文件头 |

**Fibre 接口一字不改**（`hand` 仍是 `set_angle` / `set_enable` / `set_current_limit`，只换含义：角度 0～30 → 开口 0～66 mm，
电流上限放宽到 1.8 A），新功能只走 USB 文本指令，所以协议描述不变，K230 不用改。

编译核对（GCC 12.3.1 RelWithDebInfo，`build/HV3`）：339268 字节、MD5 `18b1382c…6ffc3`，
镜像 `DummyShare/Core-STM32F4-fw_hand_v3_20261113.bin`。与板上 J6 版（`build/SBK`）逐函数比对：841 个一致，
包括 `MakeObjTree`、`CommitProtocol`、`JSONDescriptorEndpoint::*`（协议描述与 CRC 不变）；不同的 19 个都是上表的函数，
外加 `vPortFree`（抹掉地址后 objdump 逐条相同，工具误报）和 7 个 C 库函数。静态 RAM（data + bss）不变。

夹爪没接时轮询帧由关节 ACK，关节只处理节点 0 和自己的帧，现在的舵机夹爪不受影响，所以可以先刷。
刷后核对、夹爪零点设置见 `gripper_v3_design/firmware/MAIN_CONTROLLER_CHANGES.md`。回退用 `fw_stream_j6_20261024.bin`。

## 与源码的差异（“基线版”）

机械臂实际刷的是 `DummyShare/Core-STM32F4-fw_inverse3_v3.bin`。经反汇编核对，它和源码的控制逻辑相同、
常量不同。基线版只把这些常量改成实物值，**不加任何新功能**：

| 位置 | 项目 | 源码 → 实物 |
|---|---|---|
| `Robot/instances/dummy_robot.cpp` 构造函数 | 减速比 J1～J6 | 30/30/30/24/30/50 → 50/50/50/50/50/1 |
| 同上 | 方向取反 J1～J6 | 是/否/是/否/是/是 → 否/是/否/是/是/否 |
| 同上 | J2 下限 | −73 → −75 |
| 同上 | 固件运动学杆长 | 0.109/0.035/0.146/0.115/0.052/0.072 → 0.134/0.035/0.146/0.117/0.052/0.0625 |
| `Robot/instances/dummy_robot.h` | REST_POSE J2 | −73 → −75 |
| 同上 | DEFAULT_JOINT_SPEED | 30 → 80 |
| 同上 | DEFAULT_JOINT_ACCELERATION_LOW | 30 → 5 |
| 同上 | dynamicJointSpeeds 初值 | 全 1 → 0.5/0.5/0.5/1.5/1.5/1.5 |
| 同上 | isRGBEnabled 初值 | false → true |
| `UserApp/protocols/ascii_protocol.cpp` USB 处理 | `!OPEN` / `!CLOSE` | 新增：夹爪 30 / 0，回 “30 ok” / “0 ok” |

另外把 `Bsp/imu/MPU6050.hpp` 的文件名统一成 dummy-auk 的小写 `mpu6050.hpp`（Windows 下不区分大小写，内容相同）。

## 构建

需要 CMake、Ninja 和 Arm GNU Toolchain 12.x。实物固件是 **GCC 12 + `-Ofast`（CMake 的 Release）** 编的。

```bash
export PATH="$LOCALAPPDATA/Programs/arm-gnu-toolchain/12.3/bin:$PATH"
cmake -S . -B build/RwD -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build/RwD
```

- `RelWithDebInfo` 与 `Release` 编出的 `.bin` 逐字节相同，只是 ELF 多了调试信息（对比工具要用它找源文件）。
- Windows 有 260 字符路径限制：工具链要放在短路径下（不能保留 zip 里那层长目录名），构建目录名也要短（`build/RwD`）；
  路径太长时报的是 `bits/c++config.h: No such file` 或 `opening dependency file … No such file`。

产物：`build/RwD/Core-STM32F4-fw.{elf,bin,hex}`。

## 与实物固件逐函数对比

```bash
python ../../tools/firmware_compare.py build/RwD/Core-STM32F4-fw.elf \
    "../../../DummyShare/Core-STM32F4-fw_inverse3_v3.bin" \
    --nm <toolchain>/bin/arm-none-eabi-nm.exe --objcopy <toolchain>/bin/arm-none-eabi-objcopy.exe
```

需要 `pip install capstone`。结果见 `K230_Dummy_USB/docs/FIRMWARE_STREAMING_SERVO_DESIGN.md` §1.2。

**刷写前**必须先用 ST-Link 读出板上 flash 与原版 `.bin` 比对；回退就是把原版 `.bin` 刷回去。
