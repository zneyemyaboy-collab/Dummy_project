# Dummy GV5 · 66 mm 单舵机平行夹爪

**R1c · 2026-12-28 · 首件设计评审。** 新设计按黑红 Dummy-B V2 从臂的 35-20 直驱 J6 和现有 MG996R 级舵机建模。原 GV4S、原机源代码、真机驱动和工具标定没有被覆盖。本工程只做了设计与离线验证，未打板、打印、接线、烧录或上机。

[打开离线 3D 与全部试配资料](output/GV5.html) · [装配三视图](output/GV5-orthographic.png) · [12 页装配与验收](output/docs/GV5-review.pdf) · [8 页电气图纸](output/docs/GV5-electrical.pdf) · [采样曲线查看器](output/GV5-log.html)

![GV5 评审版](output/GV5-cover.png)

## 先决定能不能换

- 保留 J6 直驱。01 是开缝轴套和法兰一体的零件，夹紧 Ø5 D 轴。J5 减速器不移动，无须为此版本购置 Mini8。实物先量 13 mm 轴伸、削平面方向与长度、径向间隙和锁紧条件。输出轴承能否长期承受新增悬臂载荷尚未证实。
- 夹爪用一颗常规舵机驱动对称的双滚轮摇臂。若现有舵机的花键、耳孔、输出高度、角程、电平、温升或驱动力不满足，就不能按这份几何直接换装。优先用 [A 耳座](output/fit/TEST-A-servo-ears.stl)、[B 滚轮](output/fit/TEST-B-roller-fit.stl)、[C 嵌件](output/fit/TEST-C-inserts.stl)、[D 轴套净空](output/fit/TEST-D-unpowered-hub.stl) 四种试件。D 不能承重。
- 设计目标为共用一个受控低压主电源和一条 USB 控制链路。A 板集成控制器、CAN、降压与电子保险丝。B 板只测摇臂角度。无需外置舵机驱动器、PCA9685 或 K230 来发夹爪命令。原相机图传没有迁移。腕部线束可否只用原六芯线，取决于母线负载、接插件、板上走线及压降实测。未验证时优先在底座低压受控入口单独分出有保护的动力线对，避免把舵机电流压到六轴串联链路。
- **出厂监测镜像禁用舵机供电与 PWM。** 工程里的真实驱动路径需要本机标定和台架试验。未标定时读取磁角度原码，开度留空。电流是进入舵机总成的支路电流，不能代替绕组电流或夹持力。还没有任何实际抓取精度数据。安全停机可能掉件，先解决独立切电、支撑、防坠和夹点防护。

## 文件入口

|用途|文件|
|---|---|
|机械总装|[夹爪 33 mm 开口 STEP](output/GV5-hand-33.step) · [Dummy 整机 STEP](output/Dummy-B-GV5-review.step) · [整机预览](output/views/arm.png) · [爆炸图](output/views/exploded.png)|
|试制|[10 种自制件 STEP](output/parts/) · [7 种结构试印 STL](output/stl/) · [4 种无动力量规](output/fit/) · [机械物料和紧固件](output/GV5-mechanical-BOM.csv)|
|主控与电源板 A|[直接打开 EPRJ2](output/pcb/A/GV5-A-R1c.eprj2) · [可导入 EPRO2](output/pcb/A/GV5-A-R1c.epro2) · [逐针网络](output/pcb/A/pins.csv) · [元件外形 STEP](output/pcb/A/GV5-A-envelope.step)|
|磁角度板 B|[直接打开 EPRJ2](output/pcb/B/GV5-B-R1c.eprj2) · [可导入 EPRO2](output/pcb/B/GV5-B-R1c.epro2) · [逐针网络](output/pcb/B/pins.csv) · [元件外形 STEP](output/pcb/B/GV5-B-envelope.step)|
|元件与工艺|[电子用料汇总](output/GV5-electronic-BOM.csv) · [供电及钢网复核](electronics/README.md) · [A 板独立钢网参考](output/pcb/A/GV5-A-R1c-TopPaste.GTP)|
|源代码|[CAD 参数与零件](cad/gv5.py) · [主板与子板](electronics/design.py) · [F103 主程序](firmware/target/main.cpp) · [控制逻辑](firmware/shared/gv5_control.hpp) · [REF 补丁](ref/GV5-REF.patch) · [电脑端适配](ref/host.py)|
|固件与验收|[接口说明](firmware/PROTOCOL.md) · [台架流程](docs/bringup.md) · [实测空表](output/calibration/) · [构建产物，只供评审](output/firmware/)|

**A 板钢网注意事项**　客户端重开后可能丢失单个焊盘的助焊扩展。默认导出的钢网有 252 个窗口。单独核过的 R1c 参考层有 237 个，排除 13 个测试点和 R5 两个不装焊盘，并缩小 U4/U5 两个散热焊盘的窗口。两块板均未作板厂工艺放行，主板另有 9 个散热盘内孔。不能只用默认导出文件下单。

## 标称数据和已完成的验证

|项目|结果与限制|
|---|---|
|开合机构|R20 摇臂，设计 0～66 mm，单指 33 mm。需要至少 111.18° 的有效转角另加标定余量。全开滑块距离轨端 1.25 mm|
|尺寸|导轨桥宽 125.8 mm，中座宽 83 mm，厚约 65.9 mm 含盖板螺钉，未含插头弯折。腕心至指垫中心 195 mm，至指尖 216.7 mm|
|质量|按 PETG 等效实体体积分数 70% 的模型估算约 274.7 g，包含两块板、紧固件和线束预留。55%～100% 估算约 258～308 g。未实现 220 g 的减重愿望。水平静态 J5 重力矩约 0.329 N·m，不含工件|
|机械|回读 10 种零件，11 个 STL 检查无非配对边。夹爪子装配 180 个实例。合入原 180 个实例的整机装配体，33 mm 姿态未检出新增件干涉。28 个开度位置、6,601 组行程计算、53 条工具路径完成。J1～J5 固定的 J6 保守滚转包络与原机最小间隙约 1.5 mm。未验证线束、受力、回差或全臂轨迹|
|供电|K78LX6-3AR3 调至名义 6.0 V，模块 3 A 级，下游 TPS26630 设计限流约 2 A。不能按 3 A 连续输出理解。实物温度、保护门限、母线冲击和舵机动态需测试|
|测量|MT6816CT-STD 角码，经标定换算净开度。INA240A1 + 25 mΩ，约 0.5 V/A。设计 ADC 每通道 8 kHz，状态汇总 50 Hz。监测状态不会自动开合|
|EDA|嘉立创专业版 3.2.149 重开两份 EPRJ2 并完成严格 PCB DRC，原理图非连接标注完成。主板 52 网、291 针，传感器板 7 网、22 针。程序、原理图和 PCB 具名引脚网络逐一一致|
|计算与固件|手爪和 REF 均经 Arm GNU 12.3 交叉编译与 HEX 反向转换。主机 134,585 项断言通过，另用真实 REF 处理函数做模拟 CAN / USB 测试。未做实际电机、USB、CAN、磁场、振动和热验收|

CAD 中已经存在的 J6 原电机和壳体约 0.00247 mm³ 小交叠仍在，未算成新增件。夹爪的螺纹按简化底孔和紧固件包络建模，不能从 STEP 推断公差和锁紧扭矩。电气元件 STEP 是安装包络，不能代替采购图。限流和近目标标志不表明抓取成功。

## 原始资料与复建

保留原本地任同学视频款整机、Motor-35 源工程、当前 REF、GV4S 及项目专用 CadQuery 环境。沿用 GV4S 导轨、舵盘及摇臂几何，重新设计直驱法兰、拆分夹指、加高导轨桥支撑及壳内电子结构。参考 Motor-35 的 MCU、CAN 和 SPI 引脚，重新布板。夹爪硬件控制不需要稚晖君的双 H 桥或他未发布的 ESP32 固件。Three.js 已按 MIT 许可嵌入查看页，离线可用。

本目录作为工作目录。已有源树在上级路径。构建脚本不调用烧录器。正式评审文件保留在 output。work 是本地计算中间目录，含导入试稿、检查日志和工具缓存，不能作为版本选择依据。先读 [复建说明](docs/reproduce.md)。

[机械交叠](reports/sweep.json) · [行程和扭矩试算](reports/travel.csv) · [工具可达性](reports/drivers.json) · [滚转间隙](reports/roll.json) · [整机回读](reports/integration.json) · [质量分项](reports/mass.json) · [布板与原生验收](reports/native-eda.json) · [采样计算](reports/power-sampling.json) · [固件测试](reports/firmware-tests.json) · [标定测试](reports/calibration-tests.json)
