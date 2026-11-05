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
  `workbench/gripper_model.py`，是按实物照片做的参数化模型（±5 mm 级）。

## 质量、惯量与碰撞体（供 MuJoCo 等动力学仿真加载，**都是估计值，未称重**）

| 部分 | 来源 |
|---|---|
| 底座、link1～link6 | ROS 描述包 `dummy-ros2.xacro` 的 SolidWorks 导出值，换算到本文件的连杆坐标系（测试核对质心）；只含外壳件，**实物带电机和减速器，更重** |
| 夹爪（并入 link6） | 网格体积 × 密度：PLA 按 50% 填充 620 kg/m³、金属 2700、夹持垫 1100，舵机按 55 g |
| K230 开发板（并入 link5） | 估计 50 g，按零件体积分摊 |

惯量特征值下限 1e-7 kg·m²（xacro 的法兰惯量有零项）。整机约 5.9 kg，其中底座 3.4 kg。用于动力学仿真的定性试验够用；
要做力矩、J6 保持力这类定量分析，先实物称重或用含电机的完整装配体重算。

碰撞体：连杆用外壳 STL（MuJoCo 自动取凸包）；底座用盒子（顶面比 link1 低 2 mm，避免与 J1 转盘的凸包一直相交）；
夹爪用掌部和两只手指三个盒子（保留夹 25 mm 方块的空隙）；K230 板一个盒子。外观网格在 MuJoCo 里只显示、不参与碰撞。
零位、休息位、主观察位、抓取位、复查位都没有自碰撞（测试校验）。

## 在 MuJoCo 里加载

```python
import mujoco
model = mujoco.MjModel.from_xml_path("urdf/dummy_v2_k230.urdf")
```

文件里的 `<mujoco><compiler .../></mujoco>` 是 MuJoCo 专用选项（其他 URDF 工具会忽略）：网格按 URDF 所在目录解析、
保留外观网格、不合并静态体（`tcp`、`gripper_center`、`k230_camera_optical` 等在 MuJoCo 里是同名 body，可直接读位姿）。
URDF 里没有执行器、桌面、方块和相机，这些在仿真场景里自己加（比如把这个 URDF 转成 MJCF 后 `<include>` 进场景文件）。
手指是固定的，要在仿真里真正抓取，需要另外给手指加滑动关节。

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

> **11-05 修正**：离线辨识（`docs/KINEMATIC_IDENTIFICATION.md`）量出中线离 J6 轴约 2.5～3 mm，不是 5.5 mm。
> 5.5 mm 里其余部分是 J4 零点差 −3.22° 等造成的，发生在 J6 之前，不随 J6 转，不能当工具偏移用。
> 下面保留当时的记录，这个坐标系的数值等现场验证后再改。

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
