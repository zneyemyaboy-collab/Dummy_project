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
MERGE = False              # 独立连通域，不把相邻同色方块合成一个目标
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

# ---------------- 机器人视觉质量管线（不控制机械臂） ----------------
# 当前 J4/J5/J6 近零观察姿态：用户已确认 (144,157,72,47) 区域为机械臂误检。
# 屏蔽矩形与候选框求交，而非只判断中心；改变相机安装/大幅腕部姿态后须复核。
ROBOT_EXCLUDE_REGIONS = ((140, 150, 82, 60),)
EXCLUDE_OVERLAP_RATIO = 0.15
ROI_BORDER_MARGIN = 3
MAX_RAW_BLOBS_PER_COLOR = 12
MAX_FEATURE_CANDIDATES_PER_COLOR = 3
MAX_TOTAL_CANDIDATES = 12
MAX_TRACKS = 12
MIN_SOLIDITY = 0.72
MAX_MERGED_COMPONENTS = 1
QUALITY_PROBE_SCALE = 0.24
COLOR_AB_SCALES = {
    "RED": (18.0, 18.0), "BLUE": (18.0, 20.0),
    "SKIN": (9.0, 12.0), "YELLOW": (16.0, 20.0), "GREEN": (16.0, 16.0),
}
MAX_NORMALIZED_COLOR_DISTANCE = 1.8
MIN_COLOR_CLASS_MARGIN = 0.12
COLOR_CLASS_MARGIN_FULL_SCORE = 1.0
MAX_AB_STDEV = 18.0
MAX_L_STDEV = 32.0
MIN_PROBE_AGREEMENT = 0.66
MIN_CANDIDATE_CONFIDENCE = 0.65
SKIN_MIN_CANDIDATE_CONFIDENCE = 0.78
MIN_SELECTION_CONFIDENCE = 0.72
MIN_SELECTION_KEEP_CONFIDENCE = 0.68  # 同一TRACK进入/退出滞回，不放宽几何/颜色硬门

# 仅从连续、完整、高置信的观测缓慢更新 L；A/B 不在线学习，不扩大色域。
ADAPTIVE_L_ENABLED = True
ADAPTIVE_UPDATE_EVERY = 12
ADAPTIVE_MIN_HITS = 8
ADAPTIVE_MIN_CONFIDENCE = 0.85
ADAPTIVE_L_MAX_SHIFT = 8.0
ADAPTIVE_L_ALPHA = 0.10
ADAPTIVE_L_MAX_STEP = 1.0
SEARCH_L_MARGIN = 5  # 有界L容差贯穿所有状态，确认后不突然收窄导致闪烁

TRACK_WINDOW_SIZE = 5
TRACK_EMA_ALPHA = 0.40
TRACK_EMA_MOVING_ALPHA = 0.70
TRACK_RECOVERY_HITS = 3
TRACK_LOST_MAX_MS = 700
TRACK_STALE_MAX_MS = 250
TRACK_MAX_SIZE_RATIO_CHANGE = 0.45
TRACK_MAX_GATE_PX = 48
TRACK_MIN_GATE_PX = 18
TRACK_MAX_L_JUMP = 16.0
TRACK_MAX_AB_JUMP = 18.0
TRACK_JITTER_MAX_PX = 3.0
PLANNING_MAX_PIXEL_SPEED = 8.0
PLANNING_MIN_SAMPLES = 5

# 仅延续已经完整确认的轨迹，不能让残缺/本体候选创建新目标。
PARTIAL_TRACKING_ENABLED = True
PARTIAL_MIN_AREA = 120
PARTIAL_MIN_VISIBLE_RATIO = 0.45
PARTIAL_MAX_VISIBLE_RATIO = 1.15
PARTIAL_MIN_BBOX_IOU = 0.35
PARTIAL_CENTER_GATE_PX = 20
PARTIAL_MAX_AB_JUMP = 12.0
PARTIAL_MIN_ASPECT_RATIO = 0.28
PARTIAL_MAX_ASPECT_RATIO = 3.5
PARTIAL_MIN_FILL_RATIO = 0.28
PARTIAL_MIN_SOLIDITY = 0.45
PARTIAL_MAX_MASK_OVERLAP = 0.55
PARTIAL_MIN_GOOD_PROBES = 2
PARTIAL_MIN_CONFIDENCE = 0.75
PARTIAL_ASSOCIATION_COST_MARGIN = 25.0
PARTIAL_VISIBILITY_AREA_RATIO = 0.92
PARTIAL_VISIBILITY_BBOX_RATIO = 0.94
PARTIAL_SOLIDITY_DROP = 0.10
PARTIAL_FILL_RATIO_DROP = 0.12

# 已知的 25mm 方块表面高度先验，不是相机测出的深度或夹爪 TCP。
VISION_OBJECT_SURFACE_HEIGHT_MM = 25.0
VISION_JOINT_SAMPLE_INTERVAL_MS = 180
VISION_MAX_GEOMETRY_JOINT_AGE_MS = 250
VISION_ARM_STATIC_TOLERANCE_DEG = 0.15
