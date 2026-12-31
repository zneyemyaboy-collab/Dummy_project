# Dummy V2 · B 方案一的源码与工程验证

2026-12-29 · 标准轴双短轨 · 一块 MKS SERVO28D CAN 2830 MT · 原臂 REF + zRed v1.3

[读 8 页报告](output/pdf/B-28D-源码与可行性核查.pdf) · [查看双轨整机](../standard_shaft/output/B-标准轴双导轨-3D.html) · [给卖家的询问稿](28D-技术核实.txt) · [离线核对回包](28D-CAN回包核查.html)

**结论是继续用单块成品板，先取证再买一套。** 电脑端、REF 主控和 CAN 数据处理可由我们实现。28D 内部运行原厂固件。不带 K230 时控制路径仍然存在。没有证据表明必须加第二块驱动板或改用 RS485。目前只有离线控制验证，没有到货、实机力矩数据、加载动作固件、连接机械臂或授权生产。

## 哪些证据值得采用

|资料|核对结果|边界|
|---|---|---|
|[原厂源码答复](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/33#issuecomment-7208423347) 和 [自行烧录答复](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/30#issuecomment-7208292864)|厂家对闭环步进产品说明为闭源，未提供自刷用户程序支持|我们能维护主控端的应用逻辑。不能承诺以后重写板内电流环或补上缺失命令|
|[官方代码仓库](https://github.com/makerbase-motor/MKS-SERVO42D-57D/tree/b2797df7902ce9f1c1943187f4f0285502c2b729)|逐项核过 23 个 Git 对象。历史源码包是 C# 串口上位机。Form1.cs 第 139 行的硬件表里 6 是 28D CAN。0x31 见 72、1765 行，0x83 见 50、1857 行，未找到 0x38 常量|上位机版本不同，旧程序中找不到某条指令本身不能排除新驱动支持|
|[升级文件](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/b2797df7902ce9f1c1943187f4f0285502c2b729/Upgrade%20firmware/IAP_S42%2657D_20260822.bin)|主分支与 Upgrade-firmware 分支中的 IAP_S42&57D_20260822.bin 是同一个 83,968 字节的对象|文件名未列 28D。未验证适配性，禁止据此给 28D 刷写。未执行所下载的 PC 软件或升级文件|
|[28D 与 42D 手册对应关系](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/36#issuecomment-7126831109) 和 [电流模式答复](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/39#issuecomment-7126703310)|系列手册可以相互参考。厂家就相关问题回复没有独立的电流控制模式|设定最大工作电流、读取实时电流、直接控制力矩、测量指尖力是四种能力|
|[28D CAN 原理图](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/Hardware/MKS%20SERVO28D_CAN%20V1.0_002%20Schematic.pdf) 和 [42D CAN 原理图](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/master/Hardware/MKS%20SERVO42D_CAN%20V1.0_003%20Schematic.pdf)|两者均有 N32L403KBQ7、MT6816、GS8632、0.05 Ω 采样电阻和 TJA1051。28D 与 42D 的硬件号分别为 6 和 2，时钟连接也有差异|电路具备位置和电流采集基础。原理图不能解释 0x38 是母线、相电流、转矩分量还是计算量|

[旧 CAN 手册](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/5c6d5b2e579b18d0465b2cb0d5a8ef44970bfdf8/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf) 标注 Nov-2025，共 106 页，位置第 27 页、板型第 33 页、心跳第 44 页。未检出 38H、I_ACT 或 V_ACT。[新 CAN 手册](https://github.com/makerbase-motor/MKS-SERVO42D-57D/blob/b2797df7902ce9f1c1943187f4f0285502c2b729/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9_20261112.pdf) 标注 Sep-2026，文件日期 2026-11-12，共 118 页，第 3 页更新记录第 10 项和第 40 页均明确列出 38H。两者均标 V1.0.9。不能只凭版本号对实发板下结论。

[厂商文章中的中文分享入口](https://gitcode.csdn.net/69cb804b54b52172bc65b6a1.html)公开返回了网盘提取页，后台浏览器连接不可用，没有核到盘内目录。未从[淘宝目标商品](https://item.taobao.com/item.htm?id=729403520934)独立确认实发批次或产品专用源码。商品图另外交叉检查了[正背面丝印](https://ae-pic-a1.aliexpress-media.com/kf/Sbb967bd5450e4f57892dc02864c554bdN.png)、[绕组线环](https://ae-pic-a1.aliexpress-media.com/kf/Sba967c55e1b54970b53cae2020695c3cy.png)、[参数](https://ae-pic-a1.aliexpress-media.com/kf/S7da9c430ba8b40819937e2c87001d8a2L.jpg)和[接线示例](https://ae-pic-a1.aliexpress-media.com/kf/S2deac9c719d542e3b7b40c195c358390q.jpg)。图示丝印核对为 28D CAN V1.0，涉及 35D、RS485 或与标题不一致的图均未用于锁定 28D CAN 尺寸。图中的内部更新频率没有证明总线读数按同一速度更新。

## 用什么数据判断

- 身份看 0x40 完整原始帧，核对低位板型号 6、校准位、CAN 引导标记、原始固件字节和长度。新版第 38 页格式存在歧义，六字节帧在最终候选中只留原始字段，身份位不通过，三个字节不会被自动拆成版本和引导标志。七字节格式仍须确认硬件、校准、完整固件和引导信息。已在主控测试和上位机各验证 256 种六字节尾字段。原工作固件未更新。
- 位置 0x31 为带符号 48 位累计计数，每转 16,384。工程控制器另限 ±2,000,000。低 14 位用于开度换算，需检查方向、零位、单圈跨界和七点标定。0x31 与 0x38 在独立请求中取得。
- 0x38 是电压 mV 和电流 mA 字段。新版第 40 页把 DLC 印成 5，字段与示例实际都是 6 字节。ID 0x001 下的原始示例 `38 57 83 00 0A 1D` 解得 22,403 mV、10 mA，`38 57 5D 01 8D 7B` 解得 22,365 mV、397 mA。示例没有给出同一板、相同设置、不同负载的试验条件。
- 0x83 的配置读回只核对设定。0x98 读回的是心跳设置，默认 0 表示关闭。新手册第 50 页描述超时停车，无法证明会自动失能或保护物体不坠落。应测无流量和仅有其他轴流量两种场景。第 47、97、98 页将启动应答和完成应答分开，F4=1 不能认定已经停稳。
- [回包核查页面](28D-CAN回包核查.html)只粘贴现有回包，不发送命令。使用 **实际帧 ID**，每行从功能码到校验字节，不含 ID 与时间。先单独看同一板型的 0x40，再在 0x83 设定一致下比较两组 0x38。内置示例默认是手册演示，未接入实物。页面不改变任何授权。上位机测试采用 Node 和模拟 DOM，不含真实浏览器人工验收。
- 配置和原始回包还可使用[现有 15 项预检表](../output/接口/CAN-只读联调表.csv)。CAN 日志和仪表原始时标另存，独立核对事件至字段变化的延迟。不能用请求周期代替板内更新周期。[42D 转速更新反馈](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/42)只提供排查线索，未证明 28D 的电流有同样问题。

## 第三方实现在什么地方有用

另查了 [6 个公开项目的 22 个文本文件](public_clients.json)，核对 Git 对象后只作静态阅读。这里没有把第三方项目代码刷入任何板卡。具体复算见[互操作记录](interop.json)。

- [UrOyou 的 STM32F4 位置读取](https://github.com/UrOyou/mks_stepmotor_stm32f4/blob/92b967c8703ba3b8d783941eec56f045b4f5d229/mksf4nofreertos/user_code/device/mks.c#L88-L121)用 0x31 查询。该函数的设备地址参数只有 8 位，无法直接表达 0x3F0，所查片段还只拼接低 32 位。
- [codeloop-io 的 Python 库](https://github.com/codeloop-io/mks-servo-can/blob/ce62b63cf42c74841dd80570b6107c3d9caf6241/mks_servo_can/servo.py#L180-L186)的位置路径读取前 4 字节。按相同取法计算，完整一圈 16,384 会变成 0，-16 会变成 -1。没有直接移植该逻辑。
- [MKSCanTester 的 Rust 解析](https://github.com/mlogaj/MKSCanTester/blob/291f77b435089c5f4000254aa736f0e5d844c03f/crates/mks-protocol/src/response.rs#L320-L328)对位置和电压电流的字宽、顺序与本项目一致。[校验实现](https://github.com/mlogaj/MKSCanTester/blob/291f77b435089c5f4000254aa736f0e5d844c03f/crates/mks-protocol/src/frame.rs#L139-L144)把完整 ID 与数据相加后取低八位。公开的[24,000 mV、500 mA 用例](https://github.com/mlogaj/MKSCanTester/blob/291f77b435089c5f4000254aa736f0e5d844c03f/crates/mks-protocol/tests/protocol.rs#L713-L719)是软件测试向量，未标为板上测量。
- [作者的硬件记录](https://github.com/mlogaj/MKSCanTester/blob/291f77b435089c5f4000254aa736f0e5d844c03f/docs/hardware.md#L223-L229)为 57D CAN 1.0.6，0x38 无应答。[其版本格式注释](https://github.com/mlogaj/MKSCanTester/blob/291f77b435089c5f4000254aa736f0e5d844c03f/crates/mks-protocol/src/response.rs#L25-L29)还记录六字节版本应答可能没有单独引导字段。这个记录解释了为什么不能凭版本号、表格或底层相似性判定 28D 的功能，不构成 28D 不支持的证据。
- 新增互操作复测覆盖 30,535 个范围内位置样例、65,535 个非哨兵电流编码、1 个哨兵和 2,048 个 ID 的累加式。枚举的是数字编码范围，不能把 65,534 mA 理解成板卡量程。

## 最终候选与现有固件的区别

1. [原固件复建记录](rebuild.json)使用原工程和 8 个受控输入重建观察版，与原 350,192 字节 BIN 逐字节相同。检查过原有 17,369 个断言、完整 CAN 分发器及 240 个上位机翻位测试。
2. 本轮先以[上一轮行程预检](../commissioning/README.md)为基础，加上夹取请求发生后才发起的电流预读、夹紧方向、位置稳定、速度、状态和连续电流交叉检查。停车后核对 0x3A、0x3E、0x32、0xF1、0x31 与 0x38。所有测试阈值都是注入值，尤其不能把 350 / 520 / 600 mA 照填给任何一台实物。
3. 加入了数据延迟限制。默认上限为 0，表示未知，拒绝动作。试算范围为 1 至 70 ms，核对各字段最大取样到接收延迟，包括过滤、内部更新与传输。超过项目试算范围也拒绝动作。停车应答后等待超过已验证的延迟，再用一整组随后发起的查询复核。保持截止仍从停车应答起算 1,500 ms。该值属于试验逻辑，会请求停止和失能，可能松爪，不能搬运或吊载。
4. [完整 REF 只读集成差异](guarded/REF-observe-review.patch)已经在新目录验证能应用和链接，包含控制器、外置行程检查头、只读构建限制和测试适配。仅供评审。[控制器差异](guarded/contact-review.patch)是其子集。**只看一份，不要叠加、直接刷写或与旧补丁合并**。上一级 `contact-review.patch` 只用于复现尚未加延迟约束的反例。
5. [完整集成记录](guarded/integration.json)记录候选观察版 351,408 字节，普通 RAM 47,064 字节，较原版分别增加 1,216 与 16 字节。两版链接图都把 64 KiB CCMRAM 预留给 ucHeap。没有测出运行时堆栈峰值或实时调度余量。隔离构建拒绝带动作的编译模式，原工程和实机未改动。
6. REF 入口先按完整标准数据帧 ID 分出 0x3F0，再处理 1 至 6 号关节的 0x23、0x25 回复。0x3F1 预留作组地址。原臂 ID 解码使用高位节点、低 7 位命令，默认 0x001 落入原臂广播使能域。先独立确认速率、地址、校验和及上电状态，不能直接插到原臂。zRed 的针序与供电核对见[接入说明](../ref/接入说明.md)和[供电仿真](../simulation/README.md)。

## 最有用的反例

|测试|结果|不能据此推出|
|---|---|---|
|[回包及模式](guarded/admission-review.csv)|每版 28 类共 56 组。预检发送动作次数为零。未提供有效回包、身份错误、心跳缺失等，均未得到模拟动作许可|恒定而格式正确的读数与正常静态样本可以相同|
|[故障对照](场景对照.csv)|每版 30 类 × 144 种时序。起步前已偏高的电流原先有 120 组先起步，现为零。停车后 9 类异常共 1,296 组均未进入接触候选|中断通信时发送指令无法保证完成失能|
|[慢刷新反例](hold_example.csv)|模拟 72 至 87 ms 之间短时受阻，150 ms 更新一次时，连续 4 帧电流来自第 86 ms。未限制延迟的中间版在 150 个相位中误报 15 个|它是构造的可重复反例，不能视为实际错误率|
|[已知延迟范围](guarded/dense.json)|整数刷新周期 1 至 70 ms 和所有整数相位，2 种调度、5 种延迟方式。24,850 个短时脉冲均未触发接触候选，继续下一小步。持续受阻的 24,850 组中 20,546 组报告候选，4,304 组锁定，无继续夹紧|样本只覆盖一种运动轮廓、一次 15 ms 扰动及指定时序。短时冲击未触发停车，不能当作碰撞保护|
|[全部通道冻结](guarded/review_trace.csv)|配置中宣称的延迟上限失真时，冻结与真实停住可产生完全相同的帧。两个场景各 144 个均进入候选|不增加独立观测，软件无法区分同一输入下的不同物理状态|
|[行程复测](guarded/retest.json)|9,744 组中 6,096 完成，3,648 起步前拒绝。144 组原行程中 136 完成、8 拒绝。两次独立确认的模拟共 48 组，8 组完成，其余未续行|不支持一次慢速夹完整个行程。短行程测试成功不等于具备连续生产能力|

[回归预期变更](regression-expectations.diff)保留了初版两处测试条件变化。首步前的高电流现在被视为异常，另保留真正走过一步后的正例与保持超时测试。上一个版本的故障注入中有 6 处同类改变，见[时域测试差异](guarded/replay/expectation.diff)。最终版本还单独做了 2,004 个延迟边界与旋向组合，未知或过大的 1,864 组被拒，余下 140 组从初次停车应答计时，保持截止没有延长。

## 机械和采购判断

- [双短轨结构](../standard_shaft/README.md)保留 20.50 mm 标准轴，按 30.50 mm 机身模型，含谐波从 J6 安装面至指尖 147.75 mm。紧定螺钉中心距电机前安装面 12.07 mm，D 面至少完整覆盖 11.062 至 13.078 mm。轴伸实测 21 mm 且平面一直到末端时，最小几何长度为 9.938 mm，仍须加倒角、紧定端型与制造余量。4.50 mm 是横截面，不能抵作平面长度。
- B05 模数 0.6、20 齿，节圆半径 r = 6 mm。双齿条每转理论改变总开度 4πr = 75.398 mm。编码器一计数对应理想开度约 0.00460 mm，38 计数对应约 0.175 mm。实际精度要再考虑回差、变形、摩擦和标定。
- 对称竖直夹持，单侧所需正压力 F = S m(g+a)/(2μ)，轴端所需转矩 T = 2Fr/η。[640 组需求试算](双齿条夹持需求.csv)涵盖 20 至 500 g、摩擦系数 0.2 至 0.6、有效效率 0.6 至 0.9、向上加速度 0 或 2 m/s²、设计系数 1.5 或 2。100 g、μ = 0.4、η = 0.8、S = 2 时，静态 36.8 mN·m，向上 2 m/s² 时 44.3 mN·m。所列参数均为假设，不代表工件特性、推荐余量或电机额定能力。公式未包括偏载、工件转矩、冲击、指根弯曲与失电。
- 第一批只看[套餐四一套](../decision/28D-客服跟进.md)。此前记录含普通运费 109.29 元，未复核现价。已确认 300 套约束针对定制短轴。先核电流回读和轴端平面，再单套验证。实发无 0x38 或回传仅为设置时，当前电流反馈要求不满足。不要用重复读取 0x83、第二块电机驱动、提高电流、绕过故障或误刷升级包替代缺失的证据。
- 有条件后先验证隔离台架。把电流反馈和校准仪表、已知载荷、热态保持记录比较，在时基对齐的条件下检查响应。带载能力应实测夹力、滑移和温升，并验证独立保护。要把夹力标为 N，需有独立测力依据。未取得这些证据前，只考虑台架样机，不发 CNC 和带载运行。

## 复测入口

所有复测脚本在本目录调用，工作副本和原厂文件保存在上一级的 `work/source_audit`。默认读取已下载的公开文件。缺少缓存时可用 `python evidence.py --fetch` 获取公开仓库证据，不执行包内软件。额外产品图片的来源及哈希见 [engineering.json](engineering.json)。需保留本工程的原始 REF、编译器与原有 CAD 结果。测试使用 Python、g++、ARM GCC、CMake、Ninja 和 Node。完整流程以 [run_checks.py](run_checks.py) 为准。

[来源清单](manifest.csv) · [版本比对](evidence.json) · [完整性汇总](validations.json) · [测试说明](guarded/regression.json) · [历次分段数据](guarded/replay/confirmed_segments.csv) · [候选时序](guarded/review.csv) · [刷新测试明细](guarded/dense.csv)

报告由 ReportLab 生成并用 Poppler 逐页渲染。硬件验证或下单均不属于上述复测步骤。
