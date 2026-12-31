# Dummy Dock D1

本目录独立于实机工作台。模型使用原视频款 Dummy-B v2 装配体，面向空爪停靠。设计支持离线复核和实物量测准备，尚未达到出加工图、装机运动或无人待机条件。没有改变电机零点、限位、固件和运行标定。

- [三维评审](review/Dummy-Dock-D1.html) 可本地旋转、拆开、隐藏或透视原臂，内嵌模型，不使用网络。
- [设计评审与尺寸](review/D1-design.pdf) · [空台定位纸](review/D1-footprint-1to1.pdf) · [侧照量角](review/D1-side-check.html) · [用料明细](review/D1-BOM.csv)
- [原臂与新增件](review/D1-on-Dummy-B.step) · [新增件总装](review/D1-Dock-review.step) · [A 肘托](review/A-Elbow-support.step) · [B 挡块](review/B-Fold-stop.step) · [B 的 J23 研究副本](review/B-J23-study-only.step)
- [现场配对](review/E01-Stop-events.csv) · [局部错圈枚举](review/E02-Tilt-test.csv) · [几何与验证记录](review/engineering.md)

## 实施优先级

1. 现有托架已拆除。先核实每一轴的反馈时效、原装止挡和实际机械基准。不要靠再次急停、手扳或悬空失能采样。侧照工具可用已有正侧照片做初筛。
2. 从空台位置和托架 A 的无载样件开始。不拆 J23、不改原臂的试配优先。A 的高度和角度必须来自独立实测，桌面孔形以现场固定方案为准。
3. 标定静态倾角和光学基准。传感器支承、标靶防脱、布线及采集板还要详细设计。若 J3 在大臂稳定后确实独立下垂，再评审 B。
4. D1 名义接触姿态为 0、−74、179、0、0、0 度，旧姿态为 0、−75、180、0、0、0 度。新件会占据旧目标的一部分。两个姿态仅作设计比较，不能用作本机运动命令。不得在旧回位或上电使能逻辑下接入新件。
5. 量测、修改控制目标与路径、独立验证、承载和防护验收均完成后，才可评估现场应用。保留原软件限位，不把姿态接近、薄膜读数或相机单帧作为安全凭据。

## 复核与再生成

坐标单位为 mm。以原机械臂 J1 轴为 X、Y 零点，Z 沿底座向上。上位机使用的 Base 映射来自原始 cad_build.py。装配平移为 (35, 565, −1)，原始装配先绕 +Z 旋转 90°。实物加工前必须检查是否使用改版基座、不同垫板或夹爪支架。

源文件在 [src](src/)。在工作区根目录执行时，CAD 脚本使用 gripper_v3_design/.venv-cad，网格打包使用 K230_Dummy_USB/.venv-workbench，其他分析脚本使用带 numpy、scipy、PyMuPDF、Playwright 的本机 Python。页面验证使用无头 Chrome，不读取个人浏览器资料。各脚本只产生本地文件。

- 输入转换按 source.py、facecloud.py 顺序执行。需要项目原始 STEP 和 gripper_v3_design/tools/step_probe.py。前者核对原装 STEP 的 SHA-256，并将实体放到 work/ 的计算缓存。
- 设计及检查用 dock.py、check_joints.py、check_step.py、validation.py、foot_check.py、on_arm.py。它们在原件之外生成副本。螺钉按外径，螺纹孔以底孔圆柱表示。装配中的八个螺纹配合存在预期实体占积。
- check_geometry.py、evidence.py、observability.py 依次核对接触、局部离散姿态、现场显示、静态重力方向。最后两者还需本项目的 zero_watch 记录和 V2B URDF。
- webmesh.py、package_view.py、render.py、package_view.py、bom.py、publish.py 生成网页、图和 PDF。首次打包会跳过未生成的侧照。render.py 生成正投影后再次打包即可。snap.py、test_side.py 做离线浏览器检查。
- 重新设计时以 dock.py 全局几何为准。设计表、图纸、文字和传感器示例专门对应此版 D1，不随任意尺寸自动更新。任何改型都要重新生成并验证整套文件。

原模型存放路径不变。work/ 是可再生的本地缓存。带原臂的整机 STEP 超过 100 MB，保留在本地 review/ 目录并从普通 Git 跟踪中排除。
