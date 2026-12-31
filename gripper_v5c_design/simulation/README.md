# zRed 版 J6 与 SERVO28D CAN 台架仿真

[读 10 页报告](28D-zRed-仿真报告.pdf) · [交互波形](28D-交互波形.html) · [接线图](../output/B-CAN-线束.png) · [线束逐针表](../output/接口/B-CAN-线束表.csv) · [实测记录空表](../output/接口/J6-zRed-实测记录.csv)

**本项目只做离线仿真。** PLECS Standalone 4.8.2 运行 3 个电路、52 组基准工况、444,302 个时间点。交互页与 52 份原始 CSV 逐份比对通过。105 项数值复核全部通过，其中 12 项比较减半步长前后的结果。这些检查覆盖数值一致性，不代表硬件通过验收。未使用串口或 CAN 设备。未修改或刷写原臂及 28D 固件。新增驱动器仍只有一块成品 28D。

## 决策与未通过项

- 采用 zRed v1.3 署名指南的驱动器针序。Motor-35 的右侧 P2 可引出电源和 CAN。**实机直接取电待验**。普通 PCB 源文件和两个 Gerber 包的 79 段 CAN 走线相符。更改版 3、4 脚为电源地，不能用本线序。见[电源核查](../output/接口/J6-zRed-取电核查.md)。
- 实装电源与端子未知。12 V 标称示例在有负载时 J1 低至 11.348 V。24 V 上浮 5% 的示例在轻载时最高 25.154 V。二者越过套件资料的正常工作范围。18 V 只作中间仿真点，未经整臂兼容性评估，不应据此调整原电源。
- 六轴等效负载 2.88 A 时，叠加 VM 端 0.42 A 的压力测试使共用首段达到 3.301 A。另用新增复算脚本将 VM 负载改到 0.15 A，峰值仍为 3.031 A。两组均超过原设计声明的 3 A 筛查线。此处 2.88 A 是选择的边界工况，未测得你的机械臂实际达到该值。
- 回灌时 J1 和 VM 要分测。0.5 A、0.6 ms 回灌测试下，J1 最高 23.71 V、VM 最高 26.03 V。回灌结束时 PA3 折算 23.98 V，之后 PA3 还会升高。这种约 7.4 mJ 的注入是人为压力测试，远大于 4 mH、0.6 A 绕组约 0.72 mJ 的储能。没有把 VM 暂态等同于 J1 持续电压或负载真实回灌。
- 144 组控制与运动测试有 5 组超时。5 ms 调度、acc=2 的空载慢速夹取从 65 mm 到 1 mm，在 14.005 s 报错，开度 2.62 mm。保留速度、步长和保护阈值，模拟两次独立确认的夹取，第一段到 33 mm 用时 7.76 s，第二段用时 7.52 s。两个命令之间另等 0.5 s。在 48 组复测中，8 组获独立确认且无故障的工况完成，40 组拒绝续行。没有自动分段、自动重发、绕开接触检测或延长超时的实机逻辑。
- 60 组故障或接触测试中，5 ms 只持续一拍的异常电压回读在 6 种注入相位下只捕获 1 次。总线断开后控制器 5 ms 内报错，但命令发不出去。测试替身没有自主停机，现实中的 0x98 心跳需单机证实，独立急停和防坠仍需保留。
- 单独的参考 PI 扫描共 243 组，其中 20 组从未达到目标幅值的 90%，27 组稳态平均幅值未达到 90%。不达标项均来自静止且两路都施加 +80 mA 采样偏差的压力工况。此演示模型不代表 Makerbase 的闭源算法。

## 文件与模型

|文件|核对范围|
|---|---|
|[J6_Bus.plecs](J6_Bus.plecs) · [20 组结果](results/link.csv)|电源、共用路径、轴等效负载、线感、J1、F1 电阻、D1、VM 电容 ESR、D2、桥等效负载、PA3。向量顺序 Ibus / Iin / J1 / VM / PA3，单位 A / A / V / V / V|
|[Phase_A.plecs](Phase_A.plecs) · [17 组结果](results/phase.csv)|单相四开关桥和体二极管、低侧 R9、互补 PWM 与死区、静止参考绕组。输出 Idc / Iph / Vsh / Vab，单位 A / A / V / V。B 相是对称电路，未声称对两相实物分别测量|
|[Buck_5V.plecs](Buck_5V.plecs) · [15 组结果](results/buck.csv)|固定占空比、同步降压连续导通电路，输出 Ivm / IL / V5，单位 A / A / V。未建模轻载 PFM、内部补偿、软启动和限流|
|[全部工况和变量](results/cases.json) · [原始波形](results/traces/) · [复核表](results/numeric_checks.csv)|每次原生求解的 ModelVars、最大步长、采样点、终值和模型文件哈希。时间戳允许开关沿两侧的重复值。积分按实际时间间隔，稳态窗口避开负载跳变|
|[独立计算](results/independent.json) · [冷启动扫描](results/source_ramps.csv)|直流平衡、矩阵指数、RL 周期映射和线性上电。只把 0 ms 理想阶跃用作独立方程与 PLECS 的一致性测试，不用它直接选择保险丝|
|[元件容差](results/sense_tolerance.csv) · [PI 扫描](results/pi_reference.csv) · [未达 90%](results/pi_unreached.csv)|假设 3.3 V、12 位 ADC，固定种子 280013。静态误差扫描含零偏与理想两点校准。PI 仿真以 20 kHz、800 Hz 名义带宽、一拍延迟、50 对极等效电角度与 0.07 V/(rad/s) 反电势常数举例，未识别实机电流环|
|[驱动与热估算](results/electrothermal.csv) · [并联分流](results/contacts.csv)|54 个等效功率点与 16 个接触电阻组合。采用单节点热阻和 180 s 假定时间常数，非半导体结温、热仿真认证或电机绕组温升|
|[总线负载](results/network.json) · [差分线](results/can_line.csv)|67 组线模型。节点 0 为 REF、6 为 J6、7 为 28D。0_7 为两端终端，0_6_7 表示多装一个。I/O 电容、39 Ω 源阻、3.3 V 差分戴维南源及 15 ns 时间常数均作敏感性假设。没有厂商 IBIS、共模、EMI 或仲裁实测|
|[动作](results/motion.csv) · [两段复测](results/confirmed_segments.csv) · [故障注入](results/faults.csv)|包含真实的 B-CAN 主控头文件及 PC 驱动替身。故障表 -1 表示观察窗口内未发生。虚拟驱动对已送达的指令即时应答。运动按有限加速度和瞬时达到限速两种假设对照|
|[完整性](results/integrity.json) · [运行日志](results/run.log) · [文件哈希](核对表.csv)|覆盖 52 组固定基准，不包含 extra 下的独立复算和工作目录的临时副本|

### 参数来源与边界

新建模型，未改既有 Motor-42、原始 PcbDoc 和现机控制律。器件语法比对本机 PLECS 4.8 演示例程及组件库。电路使用同一回路参考，源、其余轴等效负载和正负测试电流都是显式工况。没有隐蔽电源。三份工程在首次复核修改前的工作副本位于 `../work/power_check/preUpdate_20261228-211312/`。权威版本为本目录的三份模型。未使用 C-Script。结构与网格检查见 [layout.json](results/layout.json)，原生求解与几何检查已做，未在交互式 PLECS 画布逐屏核对界面。

1. [Makerbase 28D CAN 原理图](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/Hardware/MKS%20SERVO28D_CAN%20V1.0_002%20Schematic.pdf)及 [CAN 系列手册 v1.0.9](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9_20261112.pdf)是接口、采样网络、相对位置、协议及时间关系的依据。系列手册中并非所有性能页都明确适用于 28D，输入工作范围另参照 [28D 套件资料](https://manuals.plus/ae/1005008634620249)。
2. 线束设计值来自[原作者说明](https://www.bilibili.com/video/BV1934y1w7XW/)。未从电源铭牌、封装名或并针数推断实装剩余电流。VCC_IN 和 PGND 线束合计视作 0.40 Ω，其中供电与等效共享电阻 0.22 Ω、末段 0.18 Ω。独立动力线场景将二者分别改成 0.05 Ω 和 0.16 Ω。F1 只作 0.05 Ω。未取得真实保险丝曲线和电源限流特性。
3. 参照 [11HS12-0674S](https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-7ncm-9-91oz-in-0-67a-3-8v-28x28x31mm-4-wires-11hs12-0674s) 的 5.6 Ω、4.0 mH 与 0.67 A 建立电气替身，并非对 28×30 套件的身份或安装确认。20 kHz 为调制假设。桥参考 [AP4008QD](https://item.szlcsc.com/2976814.html) 4.5 V 栅压条件与 [EG3013](https://www.egmicro.com/products/detail/?lang=zh&name=EG3013) 死区参数。理想体二极管模型不预测开关尖峰。
4. 输入 D1 为 [DSK34 系列](https://datasheet.lcsc.com/lcsc/DSK34_C41029.pdf)，用分段线性模型估算。D2 以 [SMF26A](https://diotec.com/en/product/SMF26A.html) 的 28.9 V、42.1 V 钳位数据估算斜率。TVS 型号后缀、脉冲宽度和热条件未复现。板载电容使用名义值。5 V 路汇总 C8、C9、C10、C11、四枚 100 nF 驱动去耦、C26、C27 合计 67.6 µF，再扫局部电容与降额案例。
5. [MD8942](https://atta.szlcsc.com/upload/public/pdf/source/20210111/C2684786_C5A17F3684CFA3101E999F532F59A797.pdf) 反馈典型 0.794 V，R2/R4 比为 5.49，推算 5.153 V。按资料反馈范围和假定电阻 ±1% 得静态 4.965 至 5.347 V。5 V 负载跃变测的是阶跃后 20 µs 时固定占空比下的功率级响应。[CL9195](https://item.szlcsc.com/2894577.html) 仅估算压差损耗。电流增益来自原理图，参考 [GS8632](https://en.gainsil.com/images/product/19_2.pdf) 与 [N32L403](https://www.nsingtech.com/product/general/n32l/n32l40x/n32l403)。编码器分辨率按 [MT6816](https://uploadcdn.oneyac.com/attachments/files/brand_pdf/magntek/EB/13/MagnTek-MT6816.pdf) 的 SPI 角度数据估算。
6. CAN 参考 [TJA1051](https://www.nxp.com/docs/en/data-sheet/TJA1051.pdf)、[SN65HVD232](https://www.ti.com/lit/ds/symlink/sn65hvd232.pdf) 及 [STM32F405 RM0090](https://www.st.com/resource/en/reference_manual/dm00031020-stm32f405-415-stm32f407-417-stm32f427-437-and-stm32f429-439-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf)。REF 200 Hz 下，每拍 6 个 8 字节命令和 6 个 8 字节反馈。夹爪同拍最多再估一对报文。参考总线条件未包含错误重传和调度阻塞。

### 复算

本次使用 Windows、Python 3.11、NumPy、SciPy、psutil、g++ 及 PLECS Standalone 4.8.2 的本地 XML-RPC。生成报告另用 ReportLab、微软雅黑、PyMuPDF、pypdf，交互验证用 Playwright 与 Chrome。所有命令均在本目录执行。脚本只操作仿真文件与本机仿真器。模型名不带中文，运行器为每次仿真用不同名称创建临时副本并关闭自己加载的模型。

新增单个工况请运行 `python replay.py --supply 24 --arms 2.88 --load 0.15 --ohm 5.6 --mh 4 --phase 0.6`，参数说明用 `python replay.py --help`。输出在 extra 子目录，每次按时间另存，不写入基准结果。复算只调用三套电路，不会把新参数套进冻结版 PDF 的结论。实机应填独立测得的 VM 端负载，不能把相电流直接填入 --load。

复核整套固定基准时使用下列顺序，结果会写入本目录的 results。先保留有用的自改数据。完整数值以 CSV、JSON 和原始波形为准，报告仅对应此次固定条件。模型和板号哈希、记录时间先后需结合本地操作系统时区阅读。

```powershell
python make_models.py
python reference.py
python plecs_runner.py
python experiments.py
python electronics.py
python network.py
python current_loop.py
g++ -std=c++17 -O2 -static -I../firmware -Wall -Wextra -Werror loop_test.cpp -o ../work/power_check/offline_ctrl.exe
& ../work/power_check/offline_ctrl.exe
python waveform.py
python check_waveform.py
python report.py
python validate.py
```

在生成模型后，本次还运行 PLECS 技能的 inspect_plecs_text.js 和 verify_plecs_cscripts.js 检查结构。结果保存在 results 下每个模型对应的 structure 和 cscripts 文本中。后续如修改拓扑需刷新这两项。实际主控基准与分发测试使用上级目录的 `python firmware/test/run.py`。主控代码没有被这次仿真替换。
