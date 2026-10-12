# K230 五色方块视觉 + PCA9685 夹爪

当前视觉主程序识别 `RED / BLUE / SKIN / YELLOW / GREEN` 五种实体方块，支持不同颜色和同色多个目标。算法使用 LAB 阈值与 CanMV 底层 `find_blobs()`，没有在 Python 中逐像素扫描整帧。

## 视觉文件

- `main.py`：视觉主入口；根据 `CALIBRATION_MODE` 进入识别或标定
- `color_detect.py`：检测、筛选、颜色冲突消解、多帧跟踪和统一输出接口
- `color_threshold_calib.py`：中央 ROI 的 LAB 现场标定
- `config.py`：所有颜色阈值、颜色中心、质量筛选和跟踪参数
- `color_block_recognition.py`：旧文件名兼容入口

`servo_test.py`、`clamp.py`、`calibrate.py` 等舵机脚本仍可单独运行。视觉主程序启动时会初始化 PCA9685，并以 `1500us` 将夹爪张开后持续保持；当前不会根据视觉结果执行闭合或抓取。

## 运行识别

1. 在 `config.py` 中设置 `CALIBRATION_MODE = False`。
2. 将 `config.py`、`color_detect.py` 和 `main.py` 同步到开发板 `/sdcard/`。
3. 在 CanMV 中运行 `/sdcard/main.py`。
4. 程序首先张开夹爪并保持，然后等待 `WARMUP_FRAMES` 帧让自动曝光稳定；连续识别 `STABLE_FRAME_COUNT` 帧后才显示目标。

停止脚本或发生异常时会关闭夹爪 PWM。若只想调试视觉而暂时不初始化夹爪，可设置 `GRIPPER_ENABLED = False`。

LCD 会显示边框、中心十字、颜色名、中心坐标、FPS 和目标数。`DEBUG=True` 时，串口定期输出候选数、面积、外接框、中心、平均 LAB、填充率和置信度。

当前识别通道为 `400x240`，`get_detections()` 返回的中心和尺寸均属于该坐标系；OSD 会自动按 2 倍缩放到 `800x480` LCD。后续机械臂标定应直接使用稳定的识别坐标，或按需要换算成归一化坐标。

## 五种颜色逐个标定

每换光源、背景、摄像头高度或一批不同表面材料的方块，都建议重新标定。

1. 固定相机、灯光和实际工作台，先不要把方块放入中央框。
2. 在 `config.py` 设置：

   ```python
   CALIBRATION_MODE = True
   CALIBRATION_COLOR = "RED"
   ```

3. 保存并同步 `config.py`，运行 `main.py`。等待自动曝光预热提示结束。
4. 将红色方块的一个典型表面放满 LCD 中央白框，不要露出桌面，也不要用手遮住方块。
5. 保持 2~3 秒，记录串口中连续多次相近的两行：

   ```text
   RED_THRESHOLD = (...)
   RED_LAB_CENTER = (...)
   ```

6. 将数值复制回 `config.py` 的同名参数。
7. 依次把 `CALIBRATION_COLOR` 改为 `BLUE`、`SKIN`、`YELLOW`、`GREEN`，对五个真实方块重复以上步骤。
8. 标定完成后设置 `CALIBRATION_MODE = False`，重新同步 `config.py` 并运行 `main.py`。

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
- `SKIN_EXCLUDE_REGIONS`：夹爪本体屏蔽区；SKIN 候选中心落入其中会被排除
- `MIN_ASPECT_RATIO` / `MAX_ASPECT_RATIO`：允许的方块透视变形
- `MIN_FILL_RATIO`：色块像素占外接框比例
- `MARGIN`：同色区域合并距离；太大会合并相邻同色方块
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

返回值只包含已经通过多帧确认的目标，并保留同一颜色的多个独立目标。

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
