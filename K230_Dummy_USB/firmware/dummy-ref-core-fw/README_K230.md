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
