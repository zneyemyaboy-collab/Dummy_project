"""独立 6D 位姿程序配置；不影响现有颜色识别/抓取入口。

贴片总尺寸为 25x25 mm，黑色 AprilTag 外边框设计边长为 20 mm。
MARKER_SIZE_MM 只能填卡尺实测黑框边长，不能把贴片总尺寸填进来。
CORNER_ORDER 必须用同帧图像和 OpenCV/标注验证后再填；其元素是
CanMV tag.corners() 的索引，按 P0左下、P1右下、P2右上、P3左上排列。
未填写任一参数时程序只显示检测结果，不输出伪造的毫米位姿。
"""

MARKER_SIZE_MM = 20.0  # 打印后实测黑色外边框，单位 mm。
CUBE_SIZE_MM = 25.0    # 用户已确认的正方体边长，单位 mm。
TAG_FAMILY = "TAG16H5"
TAG_ID = 0
CORNER_ORDER = (1, 0, 3, 2)  # 同帧 OpenCV 16h5 ID0 核对，最大角点差 1.414 px。
CAPTURE_ORDER_FRAME_ONCE = False
SAVE_FIRST_FRAME = False  # 存第一帧原图(含当时角点)，排查丢码用。
# 黑框边线拟合亚像素角点（marker_pose.refine_corners_by_edges）。离线合成真值：
# 整数角点约 24% 帧会以 ratio>=1.5 误选平面双解另一支，精化后约 0.2%。
# 2026-10-06 上板 A/B（同一静止摆位）：双解比最小值 2.00→3.25，Pitch 标准差
# 0.26°→0.02°，整数角点平均内缩约 0.13 px 使 Z 偏大约 4 mm；每次缓存未命中
# 精化实测 22~28 ms。精化失败的帧直接拒绝，不退回整数角点。
CORNER_REFINE = True

# 将贴片居中贴在原“+”面；此面定义为 Cube +Z，Tag 图案正向确定 Cube X/Y。
# 若贴在别的面或偏心，必须测量后调整，不能把标记中心当作方块中心。
MARKER_FACE = "+Z"
MARKER_INPLANE_ROT_DEG = 0
MARKER_OFFSET_MM = (0.0, 0.0)

POSE_ALPHA = 0.25
MAX_LOST_FRAMES = 3
JUMP_RESET_MM = 30.0
JUMP_RESET_DEG = 30.0
MAX_REPROJ_ERR_PX = 2.0  # CanMV 四角为整数像素，先按约 2 px 门限调试。
# 合成真值：精化角点下 1.5 仍有近正视小码选错分支，2.0 时无分支翻转、
# 接受率 96%→94%。整数角点模式下任何门槛都不安全。
AMBIGUITY_RATIO_MIN = 2.0
SHOW_RAW_POSE = False

WARMUP_FRAMES = 3
GC_EVERY_N = 30
LOG_EVERY_N = 5
TCAM_EVERY_N = 60
# 解析雅可比后每轮约 1 次投影；收敛即提前退出，上限 20 只影响难例。
MAX_PNP_ITERATIONS = 20

# 上一帧附近 ROI 检测（MarkerDetector）。运动帧中全图检测约 53 ms，占一半。
# 首次命中自动与同帧全图比对角点，差 > ROI_VERIFY_TOL_PX 即关闭 ROI。
DETECT_ROI = True
ROI_MARGIN_MIN_PX = 24     # 外扩至少 24 px：AprilTag 需四周白区，且容纳帧间移动。
ROI_MARGIN_SCALE = 1.0     # 外扩不少于 1 倍码边长，快速移动时仍在 ROI 内。
ROI_FULL_EVERY_N = 15      # 每 15 帧全图一次，保留“同 ID 多个即拒绝”检查。
ROI_VERIFY_TOL_PX = 1.0
