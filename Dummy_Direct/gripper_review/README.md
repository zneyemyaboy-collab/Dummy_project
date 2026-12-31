# Dummy V2 夹爪换装评估

2026-12-28　按黑红从臂、现用 6 V 舵机、去掉 K230、保留 J6 直驱评估。仅离线核对文件，未读写机器或运行下载的固件。

**建议保留现有 REF 和六块驱动板。** 若准备马上做开合台架，先用 PICKER 的独立串口控制思路，保持现有 6 V 电源。最终要求一条 USB 控制整臂时，采用独立 CAN 转舵机 PWM 模块。现有两套资料均不满足直接插入 J6 就能工作。

| 核对项 | 稚晖君 HandModule | 任同学 PICKER V2 |
|---|---|---|
| 与现有主控通信 | REF 发包一致，板侧程序未找到 | Arduino Nano 通过串口收指令，现有 CAN 不能直接发送 |
| 与现有舵机 | 两路 H 桥接电机绕组，不能作为三线舵机信号 | Servo 库输出形式合适，需核实电平、量程和启动行为 |
| 供电 | 电源焊盘与 2P CAN 插座分开，内部有 5 V 网络 | Nano 源码不能确定动力电源，接线表未给出完整的夹爪供电证据 |
| 机械 | 原版 J6 使用 PK513PA-H50S，未找到能直接配本机的夹爪总成 | 26 件 STEP 多为外壳和支架，无法建立完整夹爪安装尺寸链 |
| 反馈 | 具备两路角度传感器和电流检测相关电路，缺板端实现依据 | 舵机写入后返回字符串，未测位置、夹力或抓取状态 |

## 一、原版硬件能借用什么

[GitHub 原仓库](https://github.com/peng-zhihui/Dummy-Robot/tree/84453f1391c4442b5387a799571b7f67418afa2d/1.Hardware/HandModule) · [原理图](peng-zhihui/1.Hardware/HandModule/Main.SchDoc) · [PCB](peng-zhihui/1.Hardware/HandModule/HandModule.PcbDoc) · [Altium 工程](peng-zhihui/1.Hardware/HandModule/HandModule.PrjPCB) · [267 条焊盘记录](HandModule-pads.csv) · [上游文件校验](upstream.json)

- 原理图与整机 STEP 采用本地副本并核对上游 Git blob，PCB 和工程文件已从上游下载校验。原整机 [Dummy v164.step](<../../稚晖君版本/Dummy-Robot-main/4.Model/Dummy v164.step>) 中 Joint6 的直接子项为打印盖、金属件、PK513PA-H50S 和 P3。当前仓库树未识别到配套 ESP32 夹爪控制固件。主控发送端不能证明板端接收实现。
- P1 为 SH1.0-2P，1 接 CAN_L、2 接 CAN_H。供电另走 VCC_IN 和 GND 焊盘。R21 标称 120 Ω，跨接两 CAN 线。接入前应核实现机末端、现有终端数量和实际装配。电机板 P2 是 HC-ZH1.5 六芯，1/2 为 VCC_IN，3/4 为 CAN_L/H，5/6 为 PGND。[原板焊盘](../../gripper_v4s_design/power/RenV2-pads.csv)按 PCB 编号记录，不代表观察插头时的左右次序。
- U7 ESP32-PICO、U6 SN65HVD232D、U3 [DRV8833](https://www.ti.com/product/DRV8833)。驱动输出为 MOTOR_A/B 两对焊盘。U4 SY8303 经 L1 供 VCC_5V，R9 标称 1 Ω 串在 VCC_5V 与 SENSE_1_N 之间。不可把电机输出当舵机控制端或受控 6 V 电源。R19、R20 为 ALPS 角度传感器，滑端接 GPIO15、GPIO13。GV4S 是单舵机联动，若只测摇臂角度，无法独立识别某一指卡滞。
- [三份主控对比](ref_compare.json)与[原版发送代码](DummyHand-reference.txt)显示 DummyHand 构造至 SetEnable 去除空白后相同。标准数据帧 DLC 8，前 4 字节拷贝 float，0x382 表示 0～30 的目标角参数，0x381 表示 0～1 的限流参数。SetEnable(false) 发送限流 0。角度参数不能当毫米，限流指令也不能等同于 PWM 舵机断电。
- 稚晖君和任同学包内参考主控 J6 为 true / 50，当前 [REF 源码](../../K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.cpp#L36) 为 false / 1。不要整包替换。已刷固件版本未读回。
- [当前接收分流](../../K230_Dummy_USB/firmware/dummy-ref-core-fw/UserApp/protocols/can_protocol.cpp#L28)在 DUMMY_DIRECTED_IDLE_CAN 分支只收关节 1～6。未启用时 0x23、0x25 使用节点号索引关节数组。若新板要回报开度，应先独立处理节点 7、检查帧及数据长度，隔离关节状态。禁止将普通 Motor-35 当成手爪节点，原步进驱动的 0x02 用于校准。

## 二、PICKER 的可复用部分

[作者发布页](https://www.bilibili.com/video/BV1J3mABbEiT/) · [作者公开分享](https://pan.quark.cn/s/cdb13ecc4abb) · [Nano 源码](<PICKER/PICKER nona.ino>) · [Teensy 主控源码](PICKER/AR4_teensy41_sketch_v5.1.ino) · [接线表](PICKER/AR4接线电路图.xlsx) · [物料](<PICKER/BOM List Picker V2.0.xlsx>) · [六个原始文件记录](PICKER/source_files.json)

- Nano 程序文件头标注 Chris Annin 的 AR4 Arduino Nano sketch。第 75 行设串口 115200，第 103～110 行 attach A0～A7，第 132～170 行解析 SV、通道和 P 后的位置参数，调用 Servo.write 后输出 Servo Done。输入等待第 214、228 行会阻塞。源码没有 CAN、开度闭环和独立失联处置。请保留原文件头的许可和限制。
- 如果用经典 Nano，A6/A7 只支持模拟输入，不能照搬八路声明。首样只保留一路可输出的引脚，处理不合法帧和超时，将使能与开合分开。标准 Servo 库默认脉宽 1500 µs，开机直接 attach 有意外运动风险。需先断开舵机验证上电、复位、断联及重连波形。参考 [Arduino Nano 引脚](https://docs.arduino.cc/resources/pinouts/A000005-full-pinout.pdf)及 [Servo 库](https://github.com/arduino-libraries/Servo/blob/master/src/Servo.h)。
- [接线表插图](PICKER/wiring-preview.png)及 BOM 涵盖关节驱动、限位、光电和 Teensy 接口。未确认具体夹爪型号、舵机供电额定值、完整安装法兰或扩展板 PCB。主控和夹爪程序是两份工程。不要将 Teensy 驱动程序刷给 REF。
- [26 件 STEP 图览](PICKER/step_overview.png)按原文件编号排列，标注 CAD 轴向包围盒。[逐件 STEP](PICKER/step/)已回读。外壳 ZIP 目录为电机罩和臂体罩等。未检查分享里的大型安装文档及约 10 GB 视频，不能据此断言作者从未提供其他设计。
- 夸克六个原件按分享目录核对长度，保存本地 SHA-256，ZIP 与 XLSX 已通过容器完整性检查。没有独立的远端散列校验。原压缩文件来自作者，未重新打包。

## 三、针对这台 Dummy 的落地顺序

1. 先保留原夹爪、原 6 V 台式电源和 J6 直驱。电脑走 USB Fibre 到 REF，夹爪可另走 USB 串口到 Nano。此阶段两条控制线，独立试验，原 K230 的相机功能另行处理。
2. 要一条控制 USB，保留六轴驱动固件，在腕部固定侧单独做 CAN 节点，经核对后输出单路 50 Hz 控制信号。升级 REF 的命令、回包和掉线处理，验证复位不误动、不会重放旧命令，带载故障另做防坠。单舵机无额外传感器时，仅报告目标量与执行回执。
3. 再考虑 [6 V 支路](../../gripper_v4s_design/power/README.md)。先测母线容量、压降和舵机瞬态电流，分支独立保护和切断，舵机动力不能从 USB、调试口或 CAN 信号脚取电。未核实前不从 J6 串联线束取大电流。现有 6 V 与新电源不得并接。
4. [GV4S](../../gripper_v4s_design/README.md) 原图含 Mini8-50，保留直驱要新做转接件并实测 Ø5 D 轴、轴伸、夹紧和防松。建立开度映射、指尖包络及 TCP 后再做空载验收。旧开合端点、轨迹和工具标定不能直接沿用。
