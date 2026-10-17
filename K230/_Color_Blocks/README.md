# K230 五色方块视觉 + PCA9685 夹爪

当前视觉主程序识别 `RED / BLUE / SKIN / YELLOW / GREEN` 五种实体方块，支持不同颜色和同色多个目标。算法使用 LAB 阈值与 CanMV 底层 `find_blobs()`，没有在 Python 中逐像素扫描整帧。

## 视觉文件

- `main.py`：视觉主入口；根据 `CALIBRATION_MODE` 进入识别或标定
- `color_detect.py`：检测、筛选、颜色冲突消解、多帧跟踪和统一输出接口
- `npu_detector.py`：可选的 NPU 方块检测（找框+分颜色），见下方“NPU 方块检测”
- `vision_pipeline.py`：无硬件依赖的预处理、特征、质量判断、亮度适应和状态机
- `color_threshold_calib.py`：中央 ROI 的 LAB 现场标定
- `config.py`：所有颜色阈值、颜色中心、质量筛选和跟踪参数
- `color_block_recognition.py`：旧文件名兼容入口

`servo_test.py`、`clamp.py`、`calibrate.py` 等舵机脚本仍可单独运行。默认 `GRIPPER_OPEN_ON_START=False`，视觉启动/停止均不改变夹爪状态，不发送运动命令。不要在持有指针时运行独立舵机测试。

## 运行识别

1. 在 `config.py` 中设置 `CALIBRATION_MODE = False`。
2. Dummy集成工程使用下方安全热更新命令，将视觉主入口部署为 `/sdcard/vision_main.py`；不要覆盖控制器的 `/sdcard/main.py`。
3. K230的MicroPython REPL输入 `import vision_service; vision_service.start()`。首次硬件准备在调用线程进行，识别循环在后台进行。
4. 等待 `WARMUP_FRAMES` 帧自动曝光预热；连续确认后显示目标。串口控制循环不被视觉主循环占住。

停止使用 `vision_service.stop()`。只有显式启用了启动夹爪动作并初始化其PWM的会话才会清理该PWM，默认不触碰夹爪。

从项目根目录热更新（串口必须未被其他程序占用）：

```powershell
python K230_Dummy_USB/tools/upload_canmv_files.py --port COM11 --vision-only
```

更新前检查脱机运行标记、停止并验证视觉线程退出；只替换视觉模块并校验SHA256。不会重启，不改变脱机启用标记，不修改脱机动作、boot或通信协议。不在运行机械臂动作时部署。

LCD 会显示边框、中心十字、颜色名、中心坐标、FPS 和目标数。`DEBUG=True` 时，串口定期输出候选数、面积、外接框、中心、平均 LAB、填充率和置信度。

当前识别通道为 `400x240`，`get_detections()` 返回的中心和尺寸均属于该坐标系；OSD 会自动按 2 倍缩放到 `800x480` LCD。后续机械臂标定应直接使用稳定的识别坐标，或按需要换算成归一化坐标。

## NPU 方块检测（可选后端）

`config.py` 里 `DETECTOR_BACKEND = "NPU"` 时，`npu_detector.py` 先在 K230 NPU 上用 YOLOv8n 模型（红/蓝/绿/黄四类）找方块框并分颜色，`color_detect.py` 再只在这些框内（外扩 `NPU_ROI_MARGIN` 像素）做 LAB 连通域精修。连通域几何、颜色复核、跟踪、锁定与规划资格规则都不变，只是候选来源换成 NPU 框：

- NPU 没有给出框的颜色不产生候选（压掉背景里的同色干扰）；但这一色已有目标、NPU 这一帧漏检（如被夹爪挡住大半）时，这一色仍按原方式全画面扫，保持遮挡续跟；
- 框内原阈值找不到合格连通域时，按 `NPU_RELAX_L` / `NPU_RELAX_AB` 放宽阈值再试一次，结果仍须通过原有颜色分类和方差门；
- `SKIN` 不在模型类别里，始终走全画面 LAB；
- 模型加载或推理失败自动退回 `"LAB"`，原因见 `diagnostics()["npu_error"]`；LCD 左上角显示 `FPS xx NPU` 表示 NPU 正在用。

模型放在 `NPU_KMODEL_PATH`（默认 `/sdcard/nn_models/cubes.kmodel`），由电脑端 `K230_Dummy_USB/tools/nn/` 训练、编译（推荐 `compile_kmodel.py --quant-type int16`，即 NoClip 校准 + 16 位激活 / 8 位权重）后用 `fast_upload.py` 上传。NPU 模式额外占用相机 chn1（400x240 RGBP888）。默认仍是 `"LAB"`，在现场验证前不要改。

## 五种颜色逐个标定

每换光源、背景、摄像头高度或一批不同表面材料的方块，都建议重新标定。

1. 固定相机、灯光和实际工作台，先不要把方块放入中央框。
2. 在 `config.py` 设置：

   ```python
   CALIBRATION_MODE = True
   CALIBRATION_COLOR = "RED"
   ```

3. 集成工程先停止 `vision_service` 并确认线程已退出，再单独上传并运行 `color_threshold_calib.py`；不要运行控制器 `main.py` 作为标定入口。独立纯视觉工程仍可使用本目录原 `main.py` 标定入口。等待自动曝光预热提示结束。
4. 将红色方块的一个典型表面放满 LCD 中央白框，不要露出桌面，也不要用手遮住方块。
5. 保持 2~3 秒，记录串口中连续多次相近的两行：

   ```text
   RED_THRESHOLD = (...)
   RED_LAB_CENTER = (...)
   ```

6. 将数值复制回 `config.py` 的同名参数。
7. 依次把 `CALIBRATION_COLOR` 改为 `BLUE`、`SKIN`、`YELLOW`、`GREEN`，对五个真实方块重复以上步骤。
8. 标定完成后设置 `CALIBRATION_MODE = False`，重新同步 `config.py`，集成工程使用 `vision_service.start()` 恢复识别。

`RAW_MINMAX` 是 ROI 中包含高光/阴影/噪声的绝对极值；`ROBUST_RANGE` 是 2%~98% 分位范围。程序建议阈值以 `ROBUST_RANGE` 为基础再增加少量容差，通常比直接使用绝对极值稳定。

标定每种颜色时，可再分别测试方块的不同表面、近/远位置和轻微倾斜。如果漏检，先把几次可靠测量的范围取并集；如果误检背景，优先收紧 A/B，最后才收紧 L。肉色与黄色相近时，务必同时准确填写各自的 `*_LAB_CENTER`，冲突消解会选择 LAB 中心距离更近的一类。

## 需要现场调整的关键参数

颜色参数：

```python
RED_THRESHOLD
BLUE_THRESHOLD
SKIN_THRESHOLD
YELLOW_THRESHOLD
GREEN_THRESHOLD

RED_LAB_CENTER
BLUE_LAB_CENTER
SKIN_LAB_CENTER
YELLOW_LAB_CENTER
GREEN_LAB_CENTER
```

目标过滤参数：

- `MIN_AREA` / `MAX_AREA`：目标像素下限与外接框面积上限
- `DETECTION_ROI`：彩色方块的完整桌面/抓取工作区
- `SKIN_DETECTION_ROI`：SKIN 独立搜索区，避免画面两侧低色度背景
- `SKIN_EXCLUDE_REGIONS` / `ROBOT_EXCLUDE_REGIONS`：通过候选框重叠比例排除夹爪与已确认的本体区域；相机/腕姿态改变后复核
- `MIN_ASPECT_RATIO` / `MAX_ASPECT_RATIO`：允许的方块透视变形
- `MIN_FILL_RATIO`：色块像素占外接框比例
- 原生连通域禁止合并，避免相邻同色方块/背景碎片拼成伪目标；旧合并参数保留供旧脚本兼容
- `ENABLE_MEDIAN_FILTER`：若 FPS 不足，首先设为 `False` 对比
- `SKIN_MIN_AREA`：过滤木块附近阴影形成的小型低色度区域
- `SKIN_MIN_FILL_RATIO` / `SKIN_ROI_BORDER_MARGIN`：过滤稀疏纹理和被 ROI 截断的伪块
- `SKIN_MERGE`：默认关闭，避免肉色阈值把工作台碎片连成大区域
- `ENABLE_SKIN_RECT_FALLBACK`：当前默认关闭；矩形轮廓无法可靠区分浅色夹爪和工作台

稳定跟踪参数：

- `STABLE_FRAME_COUNT`：连续多少帧后确认目标，默认 3
- `SKIN_STABLE_FRAME_COUNT`：SKIN 单独的连续帧确认数量
- `POSITION_TOLERANCE`：同一目标跨帧中心移动容差
- `LOST_FRAME_TOLERANCE` / `SKIN_LOST_FRAME_TOLERANCE`：已确认目标允许短暂丢失的帧数
- `UNCONFIRMED_LOST_TOLERANCE`：当前为 0，未确认目标必须连续出现，不能断续累计成稳定目标

## 后续机械臂接口

运行期间可从模块读取当前稳定目标：

```python
from color_detect import get_detections

targets = get_detections()
```

每个目标包含：

```python
{
    "track_id": 1,
    "color": "RED",
    "cx": 320,
    "cy": 210,
    "w": 60,
    "h": 58,
    "width": 60,
    "height": 58,
    "area": 2870,
    "confidence": 0.86,
    "lab": (54, 57, 37)
}
```

返回值只包含曾通过多帧确认的目标，可能包含用于显示的 `LOST/RECOVER/OCCLUDED` 框；不能仅凭列表非空触发抓取。已确认目标被夹爪部分遮挡时，用可见颜色继续跟踪并保留ID；EST中心为估计值，严格target暂停，只在observation_target显示续跟结果，不输出遮挡基坐标。

夹爪轻微遮挡的原因、输出契约、恢复条件和人工复验见[遮挡修正说明](VISION_OCCLUSION_FIX_20260930.md)。

用户二次实物反馈后的红块漏检/黄色双框修正见[夹爪屏蔽边界修正](VISION_MASK_BOUNDARY_FIX_20260930.md)：屏蔽区外采色、五帧仅视觉重新确认、单彩色框和ASCII状态文字回退。上一版的白框已移除。

相机靠近25 mm方块后，目标上移触碰旧检测ROI边界造成的漏检，见
[近距离方块漏检修正](VISION_CLOSE_RANGE_FIX_20260930.md)。高色度ROI已扩展，
SKIN、本体屏蔽和质量硬门保持不变；没有通过放宽面积上限解决。

2026-10-01继续修复目标进入图像底部时的漏检：高色度ROI向下补齐到
240px，夹爪走廊内贴底目标通过独立颜色证据和连续五帧确认输出
`OCCLUDED`、`roi_truncated_sides=("bottom",)`。仅在LCD和
`observation_target`显示，不输出抓取基坐标；顶边、侧边、肉色及走廊外残片
继续拒绝。详情见[贴底方块修正](VISION_BOTTOM_EDGE_FIX_20261001.md)。

系统架构、误检原因、完整schema、安全门和实景验收见 [视觉系统优化说明](VISION_SYSTEM_OPTIMIZATION.md)。

本轮本地测试与最终板上实测结果见 [验证记录](VISION_VALIDATION_20260930.md)。

## 夹爪接线与独立测试

- K230 IO32 -> PCA9685 SCL
- K230 IO33 -> PCA9685 SDA
- K230 3.3V -> PCA9685 VCC（逻辑电源）
- 外部稳压 5~6V -> PCA9685 V+（舵机电源）
- 外部电源 GND、PCA9685 GND、K230 GND 必须共地
- MG996R 信号接 PCA9685 CH0

不要从 K230 3.3V 给舵机供电。夹爪接口仍位于 `gripper.py`：

```python
import gripper

gripper.open()
gripper.close()
gripper.set_pulse_us(900)
gripper.off()
gripper.deinit()
```

夹爪实测参数集中在 `config.py`：`GRIPPER_OPEN_PULSE_US = 1500`、`GRIPPER_CLOSE_PULSE_US = 700`。视觉主循环中没有夹取判断，后续接入机械臂逻辑时再根据稳定目标调用 `close()`。
