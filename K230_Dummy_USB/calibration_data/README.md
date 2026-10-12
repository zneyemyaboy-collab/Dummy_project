# 标定数据目录

该目录保存标定板定义和后续现场标定结果。

2026-10-05 重标定结果：当前视觉使用
`results/camera_intrinsics.json`、`results/vision_calibration_active.json` 和
`results/board_in_base_vision_active.json`。手眼模型随 J5 角度变化，已经在 K230
的只读 `vision_geometry.py` 中启用；独立检查最大板位姿平移误差 3.26 mm。
现场采用 1300 μs 夹爪目标完成了一次 25 mm 黄块监督抓取，记录在
`recalibration_20261005/resume_20261005/supervised_grasp_validation_20261005.json`。
`results/eye_in_hand.json` 与 `results/board_in_base.json` 仍保留旧指针标定历史，
不得与本次视觉模型混用。旧板面命令补偿未复验，运行时不再输出该补偿命令；
完整夹爪碰撞包络也尚未重新验收，自动抓取防护门仍保持关闭。

```text
calibration_data/
├── board/          可打印标定板、PNG 预览和尺寸清单
├── intrinsics/     从 K230 导出的相机内参采集图片（现场生成）
└── results/        camera_intrinsics.json 等求解结果（现场生成）
```

注意：

- 打印 SVG 时必须选择 100%，关闭“适应页面”。
- 打印后使用直尺测量 100 mm 标尺和标签黑框，实测尺寸不正确时禁止用于标定。
- `intrinsics` 中的图片必须来自正式视觉相同的 `400x240`、RGB565、180 度翻转通道。
- 移动相机、改变镜头焦距、分辨率或翻转设置后，旧结果立即失效。
- 现场原始图片可能较多，不要覆盖；最终结果必须记录所用样本和板清单摘要。

## 采集相机内参图片

先固定好相机，并把打印纸完整贴合到硬质、平整、不易弯曲的背板（例如
亚克力板、玻璃板或平整泡沫板）。不能直接手持裸纸采集。采集期间只能移动
硬质标定板，不能移动相机、改变焦距或修改分辨率。关闭占用 COM11 的
miniterm/CanMV 串口监视器后，在工程根目录运行：

```powershell
py tools/calibration/capture_client.py --port COM11
```

工具会自动完成以下工作：

1. 先检查脱机启用/运行标志及运动授权，存在时拒绝采集；仅同步无动作的 `calibration_capture.py`；
2. 启动与正式视觉相同的 400×240、旋转 180° 相机通道；
3. 每次按回车拍一张并保存到 K230；
4. 将 JPG 和元数据下载到 `calibration_data/intrinsics`；
5. 用 SHA-256 校验文件，并即时检查 AprilTag 数量、清晰度和画面覆盖率；
6. 输入 `q` 后释放相机，保持REPL，不软复位 K230。

串口在打开前设置DTR/RTS为false，采集结束及异常退出均不发送Ctrl+D。
2026-09-30曾因采集工具自动软复位重新进入脱机启动链而发生误动作，
现已移除该退出行为。恢复视觉使用显式 `vision start`，无需重启开发板。

建议采集 15～25 张合格图片。让标定板覆盖画面中央、四角和边缘，并改变
距离以及水平/垂直倾角；避免运动模糊、反光和过度倾斜。手应握在背板背面
或无图案边缘，不能让纸面弯曲，也不要遮挡标签。

生成标定板：

```powershell
py tools/calibration/generate_board.py
```

完成图片采集后求相机内参：

```powershell
py tools/calibration/calibrate_intrinsics.py `
  --images calibration_data/intrinsics `
  --board calibration_data/board/apriltag_36h11_5x6_a4.json `
  --output calibration_data/results/camera_intrinsics.json `
  --debug-dir calibration_data/results/detections
```

## Eye-in-Hand 末端相机外参照片

本机相机安装在机械臂末端，属于 Eye-in-Hand。硬质标定板必须固定在最终工作
平面，相机随末端在不同位置和倾角拍照。禁止再把 `T_base_camera` 当作常量。

每个样本必须把“一张照片”和“同一静止时刻的六轴角”绑定。先在正常控制程序中
把机械臂停稳并读取六轴角，再关闭占用 COM11 的终端，单张采集：

```powershell
py tools/calibration/capture_client.py `
  --eye-in-hand --count 1 --label eye_in_hand `
  --output calibration_data/eye_in_hand/camera `
  --joints J1 J2 J3 J4 J5 J6
```

每次只允许拍一张；采集结束后恢复正常控制程序，再换下一个姿态。至少采集 8 个
姿态，其中前 6 个用于拟合、最后 2 个保留为独立检查。拟合姿态的末端平移跨度
至少 30 mm、旋转跨度至少 15°，并确保每张照片至少完整识别 8 个标签。采集工具
只拍照和记录已提供的关节角，不会使能或移动机械臂。

## 指针尖端 TCP 枢轴标定

固定板位姿通过后，需要先求固件 TCP 到指针尖端的偏移。K230 侧
`pivot_motion.py` 可根据一个用尺子测得的近似偏移规划小角度定点旋转。
导入、`start()` 和 `preview()` 均不会运动；`move()` 每次只执行一个姿态，
并同时要求 DummyController 运动授权及专用确认口令。

```python
import dummy_controller as dc
import pivot_motion as pm

# 示例值仅展示格式，必须替换为当前工具的实测近似偏移（单位 mm）。
pm.start((0, 0, 100))
pm.preview(10, 0, 0)

dc.arm_motion("I_UNDERSTAND_MOTION", 120)
pm.move(10, 0, 0, confirm="I_UNDERSTAND_PIVOT", speed=3, acceleration=10)
```

建议分别采集 `(+10,0)`、`(-10,0)`、`(0,+10)`、`(0,-10)`、
`(+8,+8)` 等姿态。每次只执行一个姿态，观察实际笔尖是否仍位于同一固定
凹点，停止后读取 `angles`。禁止在标定纸上拖动笔尖；首次验证应先在板面
上方悬空运行，确认轨迹方向与幅度正确。

将 6 组关节角写入 `eye_to_hand/tool_tip_pivot.json` 后运行：

```powershell
py tools/calibration/calibrate_tool_tip.py `
  --input calibration_data/eye_to_hand/tool_tip_pivot.json `
  --output calibration_data/results/tool_tip_tcp.json
```

`[0, 0, 168] mm` 是当前实物经过打印板底部 100 mm 标尺验证的初始轴向
偏移：FK 计算距离为 `99.775 mm`，误差 `0.225 mm`。原先将 168 mm 减去
末端连杆 72 mm 得到 96 mm 的做法不适用于当前实物坐标，不得继续使用。

六个板触点采集完成后，使用前四个 `fit` 点并施加独立 100 mm 标尺等式约束，
可以进一步求出非轴向偏移；两个 `check` 点不参与优化：

```powershell
py tools/calibration/refine_tool_tip_from_board.py `
  --touch-points calibration_data/eye_to_hand/touch_points.json `
  --ruler calibration_data/eye_to_hand/tool_tip_ruler_100mm.json `
  --output calibration_data/results/tool_tip_tcp.json
```

当前细化结果为 `[-0.5003, 5.9701, 175.1121] mm`。标尺约束为
`100.000 mm`，板拟合 RMS 为 `2.653 mm`，两个独立检查点的中位误差和最大
误差分别为 `3.716 mm`、`4.543 mm`，已经通过验收。

## 触点采集与即时几何校验

当前快速流程使用 4 个拟合角点和 2 个独立检查点，共 6 点。每个新点在写入
前都会与所有已记录点比较成对距离；误差超过 5 mm 时拒绝写入，因此不会等到
全部采完后才发现点位或 TCP 错误。

可以直接从 COM11 读取当前角度：

```powershell
py tools/calibration/record_touch_point.py --port COM11 --name fit_marker0_tl
```

也可以把终端中读到的六轴角直接粘贴给工具：

```powershell
py tools/calibration/record_touch_point.py --name fit_marker4_tr `
  --joints J1 J2 J3 J4 J5 J6
```

旧的异常四点已完整保存在
`eye_to_hand/touch_points_attempt1_rejected.json`，不会参与新求解。

触碰点只用于求固定标定板在机器人基座中的位姿，与相机安装方式无关：

```powershell
py tools/calibration/solve_board_in_base.py `
  --touch-points calibration_data/eye_to_hand/touch_points.json `
  --output calibration_data/results/board_in_base.json
```

整理同步照片，逐张求 `T_camera_board`，最后求 Eye-in-Hand 固定外参
`T_wrist_camera`。实测相机固定在 J6 旋转轴之前的腕部壳体上，因此腕部安装
坐标系与 TCP 同原点，但朝向不包含 J6 旋转：

```powershell
py tools/calibration/prepare_eye_in_hand_dataset.py `
  --images calibration_data/eye_in_hand/camera `
  --pose-dir calibration_data/eye_in_hand/poses `
  --output calibration_data/eye_in_hand/samples.json `
  --check-count 2

py tools/calibration/solve_eye_in_hand.py `
  --dataset calibration_data/eye_in_hand/samples.json `
  --board-in-base calibration_data/results/board_in_base.json `
  --output calibration_data/results/eye_in_hand.json
```

变换链必须满足：

```text
T_base_wrist_before_j6(q1..q5) * T_wrist_camera * T_camera_board = T_base_board
```

旧 `results/eye_to_hand.json` 的固定相机 `T_base_camera` 已标记失效，不得用于运行时
坐标转换。2026-09-29 已按上述流程重新采集 6 个拟合姿态和 2 个独立检查姿态，
正式 `results/eye_in_hand.json` 已通过验收：拟合平移 RMS `1.954 mm`，独立检查
最大平移误差 `6.596 mm`、最大旋转误差 `2.438°`。

## 实物命令补偿

已使用中心、ID6、ID7、ID13 四个实测点拟合板面机器人命令补偿，并用未参与
拟合的 ID17 独立验证。该结果是板面运动误差补偿，不是手眼外参：

```text
calibration_data/results/board_command_physical_correction.json
```

该补偿不能替代或验证 `T_wrist_camera`。正确顺序为：使用当前前五轴关节角对应的
`T_base_wrist_before_j6(q)` 和有效 `T_wrist_camera` 完成视觉坐标变换，得到物理 Board 坐标；
再应用实物补偿，最后将补偿后的 Board 命令点交给 `T_base_board` 和 IK。可用
工具检查单点：

```powershell
py tools/calibration/physical_correction.py --point 91 129 -30
```

当前已实测验证的自动使用范围为 `X=53～129 mm`、`Y=53～129 mm`；工具默认
拒绝范围外点。`--allow-extrapolation` 只允许用于有人看护的边缘验证，不能直接
用于无人自动抓取。改变相机相对末端的安装位置，或改变镜头、分辨率、裁剪和旋转
设置后，Eye-in-Hand 外参失效；移动标定板或更换工具后，还必须重新验证
`T_base_board` 和板面命令补偿。

## 运行时只读视觉坐标

K230 端 `vision_geometry.py` 固化了上述三份已验收结果，并按以下顺序计算：

```text
目标中心像素 -> 去畸变相机射线
当前关节角 -> T_base_wrist_before_j6 -> T_base_camera
相机射线与 T_base_board 的 z=0 板面求交 -> physical Board X/Y
已验证区域内 -> 板面实物命令补偿预览
```

嵌入常量由 `tests/test_vision_geometry.py` 与正式 JSON 逐项核对，并进行一次
“板面点投影到像素、再反投影回板面”的数值闭环测试。运行时结果位于
`vision status` 的 `target.geometry`；该路径固定返回
`actuation_enabled=False`，不会发送机械臂运动请求。它目前把目标中心投影到板面，
不等价于已测得物体三维高度，也不能直接触发抓取。

2026-09-29 已在当前机械臂姿态另拍一张未参与外参求解的同步照片，并用
`tools/calibration/validate_runtime_projection.py` 对 6 个可见 AprilTag 的 24 个已知
角点做真机运行时复核。结果保存在
`results/runtime_projection_validation.json`：Board XY 的 RMS `4.232 mm`、中位
`4.129 mm`、最大 `6.038 mm`，验收通过。该照片因遮挡只见 6 个标签，未达到新增
手眼标定样本所需的 8 标签门槛，因此仅用于独立投影验证，没有加入拟合数据集。

2026-10-04 当前夹紧指针重新完成无关节零位补偿的六姿态同点拟合。六个训练姿态
均由用户确认仍对准同一凹点，活动指针 TCP 保存在
`results/tool_tip_tcp_active.json`：

```text
[21.60519, -1.568501, 177.4692] mm
```

拟合 RMS 为 `0.005542 mm`、最大残差为 `0.009250 mm`，姿态跨度为 `20.87197°`。
用户因时间限制明确要求跳过额外独立复核，因此记录为 `waived_by_user`，不得称为
“已独立验证”。关节零位补偿为全零；旧补偿候选已停用。上一版活动文件归档为
`results/tool_tip_tcp_active_before_raw_recal_20261004.json`。现有视觉手眼矩阵未修改，
视觉启动默认自动张开夹爪的配置仍保持关闭。
