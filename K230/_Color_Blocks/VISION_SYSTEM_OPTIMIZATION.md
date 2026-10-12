# 机器人视觉系统优化（2026-09-30）

## 现有问题与证据

旧代码已经使用RGB565采集、原生LAB阈值和三帧确认，不是简单RGB阈值识别。问题在于各层约束不足，而非仅“换一个颜色空间”。

| 问题 | 旧实现/证据 | 本次处理 |
| --- | --- | --- |
| 本体和背景误检 | 用户确认SKIN框(144,157,72,47)、LAB(40,-7,-5)实际为机械臂；旧屏蔽只检查候选中心且漏掉中部 | 所有颜色使用本体区域重叠检查，SKIN另加专用屏蔽，明确裁掉ROI边缘 |
| 相近色/混色 | 单个中央ROI均值掩盖颜色不一致，统一宽松距离阈值 | 各色A/B归一尺度、五类竞争及间隔门、三个内部统计区、色度/亮度方差、SKIN三票全一致 |
| 噪声和碎片 | 原生最小像素门低，部分颜色允许邻域合并 | 原生最小像素门前移，禁止合并，面积/长宽比/填充率/完整性硬门 |
| 连续性 | 三帧确认有基础，但无显式恢复状态、墙钟过期与跳变重确认 | 五态跟踪、有限保持、墙钟超时、尺寸/颜色/运动关联门 |
| 坐标错配 | 旧桥缓存整份几何结果1500ms，即使当前像素变化也沿用旧坐标 | 只缓存关节反馈，每帧重投影，加入姿态静止、反馈年龄和帧姿态时间差检查 |
| 高度错配 | 旧投影固定板面z=0；用户方块边长25mm | 用25mm高度先验与射线求交，板坐标Z=-25；不宣称视觉测深 |
| 负载无界 | 候选数增加会引发大量统计/跟踪工作 | 每色最多12个几何候选、3个详细候选，最多12个输出候选/轨迹，每轨迹5样本 |

光照变化、阴影、高光、相近背景均是算法敏感因素，但尚未取得包含这些条件的完整实景数据集，不能把推测写成已测结论。已记录真实黄色目标为框(88,105,49,59)、LAB(64,-8,66)，其元数据通过新规则；这不是新版本实景图像验收。

## 增量结构

`ColorDetector`的初始化、采集、LCD、清理、检测入口、五色配置、颜色冲突消解、独立阈值标定和夹爪独立脚本继续保留；没有更换固件/相机驱动/通信协议。

采集与有限超时（color_detect）
→ 可选预处理（ImagePreprocessor）
→ 原生LAB连通域与小区域统计（BlobFeatureExtractor）
→ 硬门和质量评分（CandidateJudge）
→ 时序状态机（TargetTracker）
→ 只读选择/坐标接口（VisionBridge / VisionGeometry）

RGB565只描述像素存储；LAB将亮度L与色度A/B分开，直接利用固件C层处理，避免Python整帧RGB→HSV/LAB转换。HSV适合高饱和色，但低饱和肉色的色相容易不稳定；本工程保留已有LAB现场标定，弱化L权重、限制A/B色域。依据：[嘉楠CanMV官方图像接口](https://www.kendryte.com/k230_canmv/en/main/api/openmv/image.html)。不同固件的可选统计/完整性接口可能不同，必须板上复核。

统计接口缺少标准差时，目标可作为诊断显示，但quality_verified=false，不可选为规划目标。完整性优先使用原生solidity；缺少该接口时采用填充率代理，输出solidity=null，不能等同于精确四边形/完整顶面验证。不在Python做昂贵全轮廓拟合。

亮度自适应只从连续高置信TRACK观测缓慢更新L，最大±8、单次最大1、每12帧一次。A/B不在线扩张；LOST、低质量和突变样本不参与学习，避免从背景学出误检。骤变进入恢复确认，不能保证极端光照下仍识别。

## 时序与平滑

SEARCH → CONFIRM（连续3帧）→ TRACK

TRACK → LOST（短暂显示保持，禁止选中）→ RECOVER（连续3帧重确认）→ TRACK

实物反馈后的增量修正：已确认目标部分遮挡但仍有可靠可见颜色时，`TRACK → OCCLUDED → RECOVER → TRACK`。新目标准入不放宽；残片中心不能用于手眼投影/规划，视觉续跟与严格target分离，细节见[遮挡修正](VISION_OCCLUSION_FIX_20260930.md)。

LOST超过10帧或700ms → 删除轨迹/SEARCH。未确认轨迹一旦断帧立即删除；取帧间隙超过250ms也要恢复确认。大坐标跳变/颜色或尺寸突变不能继承旧轨迹的确认资格。

静止目标使用5点中位数+EMA；移动目标使用较快EMA，避免滑窗严重滞后。小范围速度预测仅用于关联，不对丢失目标伪造新观测。暂不使用卡尔曼：没有经过测量的过程/观测噪声参数，当前低分辨率短时跟踪中EMA更轻且行为可解释。

板上初测发现质量分在0.714～0.725之间波动会触发选择阈值闪烁。新增选择滞回：TRACK首次进入仍要求≥0.72，同一已选轨迹仅在低于0.68时退出；质量缺失/丢失/恢复/超时一律立即取消资格，不能靠滞回绕过硬门。保留原始confidence并另输出confidence_smoothed；公共get_detections()即使没有新帧也会重算年龄，防止静态旧列表误报fresh。

进一步复测表明，偏亮的纯黄色即使三个探测区均为黄色、与次优类别相隔很大，也会被单一绝对中心距离过度扣分。颜色质量分因此结合“绝对颜色距离”和“类别竞争间隔”，另输出absolute_color/class_separation可解释子分数。原绝对距离、竞争间隔、纯度/方差和几何硬门保留；不是通过降低选择阈值来掩盖问题。

## 输出契约

`get_detections()`返回独立深拷贝，保留旧color/cx/cy/x/y/w/h/area字段，增加：

```python
{
    "schema_version": 2,
    "object_type": "color_block",       # 候选类别，不是语义验证
    "object_type_verified": False,
    "color": "YELLOW",
    "confidence": 0.90,                # 加权质量分，不是概率
    "center_x": 113.2, "center_y": 133.1,# 平滑像素
    "raw_center_x": 113.0, "raw_center_y": 133.0,
    "bounding_box": (88, 105, 49, 59),
    "area": 2115,                       # 阈值内像素数，不是物理面积
    "stable_state": "TRACK",
    "frame_seq": 100,
    "frame_timestamp_ms": 12345,
    "last_observed_timestamp_ms": 12345,
    "timestamp_kind": "snapshot_return",
    "jitter_rms_px": 0.6,
    "pixel_speed_px_s": 1.0,
    "fresh": True, "quality_verified": True,
    "eligible_for_selection": True,
    "planning_ready": True,             # 检测层仅表示像素规划条件
    "top_face_center_verified": False,
    "actuation_enabled": False
}
```

数据中心是“可见颜色连通域质心”，不是已验证的立方体顶面几何中心。保存原始观测供坐标投影，平滑像素供连续显示/规划预览。EMA像素不能无条件与运动中的相机姿态组合。

桥接层target另外包含geometry、base_coordinates_mm、pixel_planning_ready、grasp_ready。桥接层planning_ready还要求姿态年龄/时间差≤250ms、最近连续静止反馈、Dummy READY、已验证板面XY区域；无几何模块时planning_ready=false。每180ms只读关节，Base坐标日志最多每秒一次；每帧重新投影当前原始像素。串口与vision_service.status()可读这些字段。

时间戳是取帧返回时间，不是真实曝光同步。姿态静止检查只能降低时间错配风险，不能替代运动相机的曝光-关节同步。单目投影依赖已知平面高度；方块尺寸改变、桌面/板移动、倾斜物体都必须更新并验证先验。

旧指针补偿只保留在默认板面数学接口，不用于25mm物块顶面；没有使用已失效指针TCP执行动作。空夹爪TCP、顶面中心、姿态和碰撞几何未验收，grasp_ready始终false。规划预览不是抓取执行授权。

运行时限制任务颜色（在K230的MicroPython REPL，不是PC PowerShell）：

```python
import vision_main
vision_main.set_target_color("YELLOW")
# 恢复五色任务选择：
vision_main.set_target_color(None)
```

检测仍保留五色；只读桥只选择任务指定颜色，并保持同一track_id以免多目标抢占。旧schema仍可显示，但不会获得新规划资格。

## 调试与性能

LCD：FPS、数量、状态、每目标置信度。串口：原始/过滤候选、预算舍弃、拒绝原因、LAB适应量、统计次数、分阶段耗时。vision_service.status()携带相同diagnostics；周期GC时记录heap_free_bytes（固件支持时）。

不开Python逐像素扫描，不新增整帧副本，保留硬件视频显示。统计调用每帧最多45次；跟踪/历史有明确上限。拥挤场景可能舍弃较小目标，应查看budget_dropped而非声称全部目标均可输出。原生find_blobs的扫描耗时仍依赖场景，必须实测；候选门不是硬实时保证。CPU占用和板上FPS不能由PC测试推定。

## 验证与现场验收

离线入口（项目根目录）：

```powershell
python K230_Dummy_USB/tests/test_vision_pipeline.py
python K230_Dummy_USB/tests/test_vision_bridge.py
python K230_Dummy_USB/tests/test_vision_geometry.py
python K230_Dummy_USB/tests/test_vision_service.py
python K230_Dummy_USB/tests/test_offline_motion_test.py
```

新测试直接调用生产质量/跟踪/桥代码，并用假图像接口验证实际ColorDetector整条处理路径、统计预算和已记录本体候选被提前屏蔽；高度数学闭环验证到1e-7mm，仅表示数值正确，不是实际物理定位精度。

必须补做、不移动机械臂的现场验收：

1. 空工作区至少60秒，加入夹爪本体、手、线材、相近背景，记录是否有eligible目标。
2. 五色各自摆放、同色多目标，记录召回/误检、颜色竞争、拒绝原因；黄色ID17当前目标先验收。
3. 手动缓慢移动方块，记录track_id连续性、中心最大帧间跳变和jitter；轻微遮挡应OCCLUDED续跟且禁止规划，完全丢失应LOST有限保持；无遮挡恢复需RECOVER重新确认。
4. 方块旋转0/15/30/45度，改变桌面位置/相机距离、正常照明亮暗；记录丢帧、置信度和ROI/遮挡边界。
5. 连续运行至少10分钟，记录平均/最低FPS、特征耗时、heap变化和Dummy心跳失败数；硬件能力接口缺失必须报告。
6. 位置链用实测点复核：当前空夹爪工具、物块顶面/中心、手眼模型误差不能仅靠像素平滑宣称可直接抓取。

颜色/外观完全相同的非目标，仅凭颜色和通用方形特征不能保证区分；当前屏蔽仅针对已确认观察姿态。需固定有效工作区/更新屏蔽，必要时加入标记、顶面轮廓或经过数据集验证的语义识别。不能保证所有环境“零误检”。

热更新见README：必须无脱机running标记、停止视觉线程后再替换文件。默认保留原脱机上电策略；如果原启用标记仍在，用户重新上电仍可能执行原授权动作。不要用重启来测试本次视觉更新。
