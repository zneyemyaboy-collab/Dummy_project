# Dummy V2 + K230 的 URDF

`dummy_v2_k230.urdf` 由 `workbench/urdf_export.py` 生成，**不要手改**。改了运动学、夹爪模型或视觉标定后：

```bash
.venv-workbench/Scripts/python.exe -m workbench.urdf_export            # 重新生成
.venv-workbench/Scripts/python.exe -m workbench.urdf_export --check    # 只检查是否过期
```

`tests/test_urdf_export.py` 会在文件过期时失败。

## 约定

- 单位：URDF 里是米和弧度；`base` = 固件 Base 坐标系（+Z 向上，J1 轴在原点）。
- 关节 `j1`～`j6` 的值就是固件 `joint_angles()` 返回的实际角（换成弧度），限位取 `canmv/dummy_interface.py`。
  链条与 `canmv/dummy_kinematics.forward_kinematics` 逐项一致（测试随机抽 200 组姿态，误差 < 1e-6 mm）。
- 只有 6 个可动关节；夹爪手指固定在夹住 25 mm 方块的位置。工作台 3D 仍按舵机脉宽画张合。
- 外观：机械臂用 ROS 描述包的外壳 STL（复制到 `meshes/arm`，没有电机和减速器）；夹爪与 K230 开发板来自
  `workbench/gripper_model.py`，是按实物照片做的参数化模型（±5 mm 级）。没有碰撞体和质量惯量。

## 坐标系

| 名称 | 挂在 | 数值 | 来源与状态 |
|---|---|---|---|
| `tcp` | `link6` | 法兰（J6 输出端外 72 mm） | 固件 TCP，与 `T_base_tcp` 一致 |
| `wrist_before_j6` | `link5` | 与 `tcp` 同原点，姿态只到 J5 | 固件 `T_base_wrist_before_j6`；相机标定的基准 |
| `gripper_center` | `tcp` | (0, 0, 125) mm | 抓取代码（`auto_grasp`）使用的夹爪中心，写死 125 mm、无横向偏移 |
| `gripper_center_measured` | `tcp` | (0, **+5.5**, 125) mm | 两指实际中线，**只记录，抓取 / 放置还没用**（见下） |
| `finger_pad_minus_y` / `finger_pad_plus_y` | `tcp` | (0, ∓12.5, 125) mm | 夹 25 mm 方块时两侧夹持垫中心（名义值，未含中线偏移） |
| `k230_camera_optical` | `wrist_before_j6` | `T_wrist_camera_at_j5_60` | `calibration_data/results/vision_calibration_active.json`；OpenCV 约定（z 光轴、y 向下） |

### 实测中线偏移（`gripper_center_measured`）

两指合拢时真正的中心不在 `gripper_center`，而是沿工具 +y（夹紧方向）偏几毫米，这是放回原位一直偏 5～7 mm 的来源
（`docs/VISION_SERVO_OVERVIEW.md`）。

- **采用值 +5.5 mm**：10-18 参考帧闭合时，方块被沿纸面 −y 推了 5.5 mm（主观察位复测 121.0 → 115.5 mm），
  换算到工具坐标系为 (0.07, 5.50, 0.16) mm。同一相机姿态前后对比，相机模型误差基本抵消，是最直接的测量。
  同天两次闭合验收的伺服横向修正 5.19 / 5.61 mm 与之一致。
- **对照**：10-21～10-23 新摆放下 10 次伺服收敛时的横向修正换算到工具系，中位 −3.8 mm（3.4～4.4 mm），即中线在 +y 侧约
  3.8 mm。方向一致；数值小 1.7 mm，可能含新摆放下的相机模型误差。
- 用它补偿放置前，需要先到现场比较“按 `gripper_center` 放”和“按 `gripper_center_measured` 放”的落点。

### 相机（`k230_camera_optical`）

视觉标定是“安装位姿随 J5 线性变化”的模型：以 J5 = 60° 为中心，每 50° 约变化
(4.4, −1.3, 2.8) mm 和 (−0.6, 1.5, 2.3)°。URDF 的固定关节表达不了这一项，这里放的是 J5 = 60° 时的安装位姿；
视觉代码（`canmv/vision_geometry.py`、`tools/grasp/cube_localization.py`）照旧在此基础上按 J5 叠加修正。
测试校验了：J5 = 60° 时与完整模型完全一致；J6 转动不带动相机；其他 J5 时两者只差这项线性修正。
