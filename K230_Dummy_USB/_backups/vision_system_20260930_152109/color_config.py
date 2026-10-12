# ============================================================
# K230 方块视觉 + PCA9685 夹爪工程配置
#
# 视觉现场需要调整的阈值、筛选和跟踪参数集中在本文件。
# LAB 范围：L=0..100，A/B=-128..127。
# ============================================================

# ---------------- 摄像头 / 显示 ----------------
LCD_W = 800
LCD_H = 480
PROC_W = 400       # 5:3 识别通道；OSD 会自动缩放到 800x480
PROC_H = 240
# 覆盖桌面上方摆放区和夹爪之间的抓取区；坐标属于 400x240 识别通道。
DETECTION_ROI = (0, 40, PROC_W, 190)
# SKIN 与浅色夹爪/白色工作台接近，只在夹爪之间的有效工作区搜索。
SKIN_DETECTION_ROI = (70, 40, 280, 190)
# 左右夹爪进入画面下半部的区域。SKIN 候选中心落入这些区域时直接排除。
SKIN_EXCLUDE_REGIONS = (
    (0, 128, 145, 112),
    (275, 128, 125, 112),
)
ROTATE_180 = True
LCD_ENABLED = True

# K230 v1.8 当前明确支持 auto_exposure()；旧 OpenMV 的
# set_auto_gain()/set_auto_whitebal() 在本固件 stub 中是不支持占位符，勿调用。
AUTO_EXPOSURE = True
WARMUP_FRAMES = 30
LOCK_EXPOSURE_AFTER_WARMUP = False

# ---------------- 五色 LAB 模型 ----------------
# 下面的初值已经按当前工作台画面中的五个真实方块取样，并在 2%~98%
# 分位范围外增加了容差。若更换灯光/背景/材料，仍应重新现场标定。
RED_THRESHOLD = (15, 45, 30, 65, 15, 55)
BLUE_THRESHOLD = (20, 60, 0, 35, -75, -40)
SKIN_THRESHOLD = (40, 64, -18, -3, -15, 18)
YELLOW_THRESHOLD = (38, 80, -35, 5, 40, 85)
GREEN_THRESHOLD = (15, 50, -55, -15, 5, 55)

COLOR_THRESHOLDS = {
    "RED": RED_THRESHOLD,
    "BLUE": BLUE_THRESHOLD,
    "SKIN": SKIN_THRESHOLD,
    "YELLOW": YELLOW_THRESHOLD,
    "GREEN": GREEN_THRESHOLD,
}

# 每种颜色实体表面的 LAB 中心值。冲突时（尤其 SKIN/YELLOW、RED/SKIN）
# 按平均 LAB 到这些中心的距离选择唯一类别，也需要随阈值一起现场标定。
RED_LAB_CENTER = (27, 47, 37)
BLUE_LAB_CENTER = (37, 15, -56)
SKIN_LAB_CENTER = (48, -6, 5)
YELLOW_LAB_CENTER = (55, -15, 59)
GREEN_LAB_CENTER = (29, -36, 29)

COLOR_CENTERS = {
    "RED": RED_LAB_CENTER,
    "BLUE": BLUE_LAB_CENTER,
    "SKIN": SKIN_LAB_CENTER,
    "YELLOW": YELLOW_LAB_CENTER,
    "GREEN": GREEN_LAB_CENTER,
}

COLOR_DRAW = {
    "RED": (255, 0, 0),
    "BLUE": (0, 100, 255),
    "SKIN": (255, 180, 120),
    "YELLOW": (255, 255, 0),
    "GREEN": (0, 255, 0),
}

COLOR_ORDER = ("RED", "BLUE", "SKIN", "YELLOW", "GREEN")

# 兼容早期代码使用的 (名称, 阈值, 绘制色) 表。
COLORS = [
    (name, COLOR_THRESHOLDS[name], COLOR_DRAW[name])
    for name in COLOR_ORDER
]

# ---------------- Blob 质量过滤 ----------------
# 3x3 中值滤波仅做一次，由底层 image API 执行，不在 Python 中逐像素处理。
# 若现场 FPS 不足，可先改为 False。
ENABLE_MEDIAN_FILTER = False
MEDIAN_KERNEL = 1

PIXELS_THRESHOLD = 80      # 400x240 下 find_blobs 初筛像素数
AREA_THRESHOLD = 120       # 400x240 下最小外接矩形面积
MERGE = True
MARGIN = 3                 # 太大容易把相邻同色方块合成一个
SKIN_MERGE = False         # 防止低色度工作台碎片与肉色目标跨区域合并

MIN_AREA = 300             # 排除当前机械结构产生的约 200 像素小色块
SKIN_MIN_AREA = 500        # 排除原木块附近/其它物体阴影产生的小型低色度区域
SKIN_MAX_BBOX_AREA = 7000  # 排除把肉色块与大面积工作台连在一起的颜色 Blob
SKIN_MIN_FILL_RATIO = 0.42 # 保留被遮挡/反光的真实目标，边缘伪块另行过滤
# 低色度背景容易在检测区边缘形成被截断的假方块；机械臂也不应夹取
# 只露出一部分的目标，因此 SKIN 候选必须完整落在 ROI 内部。
SKIN_ROI_BORDER_MARGIN = 6
MAX_AREA = 30000           # 外接矩形面积上限，过滤大块背景
MIN_ASPECT_RATIO = 0.55
MAX_ASPECT_RATIO = 1.80
MIN_FILL_RATIO = 0.38      # pixels / (width * height)
IDEAL_FILL_RATIO = 0.78

# 颜色距离中降低 L 的权重，主要依赖 A/B，增强阴影/亮度变化容忍度。
LAB_L_SCALE = 55.0
LAB_A_SCALE = 42.0
LAB_B_SCALE = 42.0
LAB_L_WEIGHT = 0.35
MAX_COLOR_DISTANCE = 2.20
MIN_CONFIDENCE = 0.30
CENTER_SAMPLE_SCALE = 0.60  # 用方框中央区域求平均 LAB，减少背景干扰

# 同一实体进入多个阈值时的空间冲突判定。
CONFLICT_IOU_THRESHOLD = 0.25
CONFLICT_INTERSECTION_RATIO = 0.55

# 当前实测中 SKIN 颜色 Blob 已能连续检出。矩形轮廓无法可靠区分肤色块和
# 工作台边缘，默认停用，避免把阴影/桌面轮廓补成 SKIN；仅在颜色 Blob
# 完全无法检出且重新标定后再考虑开启。
ENABLE_SKIN_RECT_FALLBACK = False
SKIN_RECT_EVERY_N_FRAMES = 3
SKIN_RECT_THRESHOLD = 8000
SKIN_RECT_ROI = SKIN_DETECTION_ROI
SKIN_RECT_MIN_AREA = 350
SKIN_RECT_MAX_AREA = 12000
SKIN_RECT_MAX_COLOR_DISTANCE = 0.65

# ---------------- 多帧稳定 ----------------
STABLE_FRAME_COUNT = 3
SKIN_STABLE_FRAME_COUNT = 3 # 连续三帧确认；未确认轨迹不允许断帧累计
POSITION_TOLERANCE = 24
UNCONFIRMED_LOST_TOLERANCE = 0 # 未确认目标必须连续出现，断一帧即重新计数
LOST_FRAME_TOLERANCE = 10
SKIN_LOST_FRAME_TOLERANCE = 10 # 约 0.6 秒短时保持，减少浅色块闪烁
TRACK_SMOOTHING = 0.45      # 新观测权重，0..1

# ---------------- 调试 / 标定 ----------------
DEBUG = True
SUMMARY_EVERY = 30          # 每 N 帧打印一次，避免串口输出拖慢帧率
GC_EVERY = 60

# ---------------- Dummy USB 集成 ----------------
# None 表示从全部稳定目标中选择最接近画面中心的一个；也可指定
# "RED" / "BLUE" / "SKIN" / "YELLOW" / "GREEN"。
INTEGRATION_TARGET_COLOR = None

# True 时运行 main.py 会进入中心 ROI 标定，而不是普通识别。
CALIBRATION_MODE = False
CALIBRATION_COLOR = "RED"   # RED / BLUE / SKIN / YELLOW / GREEN
CALIBRATION_ROI_SIZE = 80
CALIBRATION_LOW_PERCENTILE = 0.02
CALIBRATION_HIGH_PERCENTILE = 0.98
CALIBRATION_L_MARGIN = 5
CALIBRATION_AB_MARGIN = 7
CALIBRATION_PRINT_MS = 500

# ---------------- PCA9685 / MG996R 夹爪舵机 ----------------
# 视觉主程序不得自动改变夹爪状态。标定时夹爪可能正在夹持指针，自动张开会使
# 指针掉落并使 TCP 失效；后续抓取必须由显式状态机单独控制夹爪。
# K230 单独上电只启动 Dummy 通信监控，不会运行本视觉入口。
I2C_ID = 0
I2C_SCL_PIN = 32
I2C_SDA_PIN = 33
I2C_FREQ = 100000
PCA9685_ADDR = 0x40

SERVO_FREQ = 50
SERVO_PULSE_MIN_US = 500
SERVO_PULSE_MAX_US = 2500

GRIPPER_ENABLED = True
GRIPPER_OPEN_ON_START = False
GRIPPER_REQUIRED = True      # 仅在显式启用启动动作时生效
PCA9685_CHANNEL = 0
GRIPPER_OPEN_ANGLE = 90
GRIPPER_CLOSE_ANGLE = 0
GRIPPER_OPEN_PULSE_US = 1500
GRIPPER_CLOSE_PULSE_US = 700

SERVO_TEST_ANGLES = (90, 45, 0, 45, 90)
SERVO_TEST_HOLD_MS = 1500

GRIPPER_PIN = 52
GRIPPER_CHANNEL = 4
GRAB_AREA_THRESHOLD = 500
GRIPPER_TEST_MODE = False
GRIPPER_SWEEP_MS = 2000
