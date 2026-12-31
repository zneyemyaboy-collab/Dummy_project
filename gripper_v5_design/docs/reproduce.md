# GV5 离线复建

在 gripper_v5_design 目录运行。默认不接 USB、CAN 或下载器。重建会刷新对应的输出文件，若已经手改，先在独立副本中运行。Python 3.11、CadQuery 2.8、VTK、NumPy、Pillow、Shapely 2、ReportLab、PyMuPDF、CMake、Ninja、本机 g++ 和 Arm GNU 12.3 均沿用本机现有环境。工作区保留在初始桌面 Dummy project 目录层次。

## 结构与查看页

原始参考放在上级 1.Dummy V2任同学整理 目录内。cad/base 保存从本项目 GV3 与 GV4S 截出的几何函数、J6 缓存几何及 STEP 读取工具。手爪模型不复制 J5 的 Mini8 到末端。cad/gv5.py 中坐标零面位于 J6 前脸沿轴前移 12.5 mm。实际整机对位用原 CAD 的圆柱止口回算。轴伸、螺纹、花键与热压嵌件仍需实测。

~~~powershell
$cad = '..\gripper_v3_design\.venv-cad\Scripts\python.exe'
& $cad cad/build.py mass parts module views mesh
& $cad cad/verify_assembly.py
& $cad cad/arm.py
& $cad cad/roll.py
& $cad cad/projections.py
python viewer/pack.py
python viewer/test.py
python docs/review.py
~~~

cad/verify_assembly.py 在中位执行全配对候选检查，其他位置仅重算相对变换发生改变的对象。门槛 0.001 mm³。此检查不含线束、手、弹性、公差和螺纹牙型。cad/roll.py 用同轴圆柱保守覆盖各段，排除随动的轴段，针对原装配静态姿态复核固定件净空。实际允许角度需由线束和实机限位决定。

STL 单位 mm。07 默认以槽臂下表面朝平台，08 以大侧面朝平台；07 的悬挑、08 的加强筋和 09 通风孔可能需要支撑。不要使用未经工艺验证的打印法兰作为承力零件。零件目录为 10 份 STEP，需两件的 07、08、10 按物料表复制并装配。保存视图只保存浏览器渲染图，不含尺寸标注，正式核对用正投影图。

## 电气

electronics/design.py 是元件与引脚定义。electronics/route.py 为固定电源树和本地短距离栅格布线，辅助程序 electronics/grid.cpp 由本机 g++ 构建。复建铜线会改变设计记录，不能直接与已复核的 EPRJ2 交付混用。若只想复核当前记录，可跳过 route.py，直接运行 verify.py。

~~~powershell
python electronics/layout_check.py
python electronics/route.py
python electronics/verify.py
python electronics/budget_checks.py
python electronics/native.py
python electronics/print_schematics.py
python tools/bom.py
~~~

初稿由 native.py 写入 work 的 regenerated.epro2，交付目录中的 EPRJ2 是本机专业版实际导入、同步属性、设置未连接引脚、复核后保存的工程，EPRO2 是从该工程再次导出的快照。两者不能用 regenerated 文件覆盖。重新导入时要重新同步通道 ID，核对引脚编号、方向、网络、制板层、铜区避让、焊盘/过孔工艺和钢网。参考模板来自本地已验证 Motor-42 改版的层叠默认记录。A 板固定内层铜区按本次布线计算生成，不会随手工移动的过孔自动重建。手工改板后务必重画相应内层铜区或转换为重新计算的铺铜。

[原生验证结果](../reports/native-eda.json)对应已交付的 R1c。netcheck.py 与 cam_audit.py 需要工作目录里的本次原生导出记录。以下命令检查已取得的记录，不会启动 EDA 或替代重新实测。制造检查文件包含板厂层格式，不能用于自动下单。

~~~powershell
python electronics/netcheck.py 4 4
python electronics/cam_audit.py
~~~

## 手爪与 REF

硬件代码基于 STM32F103CBT6。芯片头文件、启动和链接脚本从任同学版 dummy-35motor-fw 本地目录读取，控制、采样和通信状态机在本目录维护。若编译器不在默认路径，可为当前进程设置 ARM_GCC_BIN。控制板没有沿用步进电机的驱动程序。以下仅编译和模拟，不烧写。

~~~powershell
python firmware/build.py
python ref/prepare.py
python firmware/test/test_all.py
python firmware/test/test_ref_integration.py
python tools/check_calibration.py
python ref/host.py
~~~

第一条构建 monitor 默认固件，禁止 6 V 舵机支路和 PWM。ref/prepare.py 从当前 K230_Dummy_USB/firmware/dummy-ref-core-fw 复制源文件到 work/ref-source，保留原 J6 直驱参数，在副本中追加端点，编译 DUMMY_DIRECTED_IDLE_CAN、DUMMY_STANDBY_POWER、DUMMY_RGB_RING 全开组合。补丁 [GV5-REF.patch](../ref/GV5-REF.patch) 记录差异，已用 git apply --check 仅作检查。原板另有未提交的修改，源树变化后应重新对照 [输入指纹](../reports/ref-inputs.json)。不要将补丁直接叠加到不同基线。新端点改变接口目录，必须使用匹配的上位机。

假负载资格试验用 firmware/build.py 的 --load-only 构建。该构建在 work/f103/fixture-only，与交付镜像隔离，仅在断开舵机的独立试验台用于短时间供电。默认 --calibration 加实测审定文件只验证带标定的测量版本，另加 --enable-drive 才编译允许运动的版本。实测记录为空时不提供运动版镜像。测试中带合成参数的驱动路径只编译到临时对象文件，不能用于实际装置。

[台架说明](bringup.md) · [协议和故障处理](../firmware/PROTOCOL.md) · [原理与封装](../electronics/README.md)

已完成的离线测试与真实装机验收相互独立。没有验证实际 USB 枚举、总线时序、安装后的舵机控制电平、生产批次、位置重复性、接触力或安全等级。
