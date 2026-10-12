"""K230 CanMV: detect flesh/red/yellow/blue/green square blocks.

Run this script from the CanMV IDE.  The thresholds below are starter values;
replace them with values measured by calibrate_thresholds.py at your site.
"""

import gc
import os
import time

from media.sensor import *
from media.display import *
from media.media import *


# -------------------------- User-adjustable settings --------------------------

FRAME_WIDTH = 320
FRAME_HEIGHT = 240
DISPLAY_FPS = 30

# LAB tuple: (L min, L max, A min, A max, B min, B max)
# These ranges are intentionally separated to reduce flesh/red/yellow overlap.
COLORS = (
    ("FLESH",  (30, 90,    5,  30,    0,  35), (255, 170, 130)),
    ("RED",    (15, 80,   31, 127,    5, 127), (255,   0,   0)),
    ("YELLOW", (50, 100, -20,  30,   36, 127), (255, 255,   0)),
    ("BLUE",   (10, 80,  -40,  40, -128, -10), (  0, 100, 255)),
    ("GREEN",  (10, 90, -128, -10,  -10, 100), (  0, 255,   0)),
)

# Search only inside this rectangle.  Shrink it if the work area is fixed.
DETECT_ROI = (0, 0, FRAME_WIDTH, FRAME_HEIGHT)

MIN_PIXELS = 120
MIN_RECT_AREA = 180
MIN_SIDE = 10
MAX_SIDE = 150
MIN_ASPECT_RATIO = 0.72
MAX_ASPECT_RATIO = 1.38
MIN_FILL_RATIO = 0.35
OVERLAP_IOU = 0.45


def rect_iou(a, b):
    """Intersection-over-union for two (x, y, w, h) rectangles."""
    ax1, ay1, aw, ah = a
    bx1, by1, bw, bh = b
    ax2, ay2 = ax1 + aw, ay1 + ah
    bx2, by2 = bx1 + bw, by1 + bh

    ix1 = max(ax1, bx1)
    iy1 = max(ay1, by1)
    ix2 = min(ax2, bx2)
    iy2 = min(ay2, by2)
    iw = max(0, ix2 - ix1)
    ih = max(0, iy2 - iy1)
    intersection = iw * ih
    if intersection == 0:
        return 0.0
    union = aw * ah + bw * bh - intersection
    return intersection / union


def is_square_blob(blob):
    w = blob.w()
    h = blob.h()
    if w < MIN_SIDE or h < MIN_SIDE or w > MAX_SIDE or h > MAX_SIDE:
        return False

    aspect = w / h
    if aspect < MIN_ASPECT_RATIO or aspect > MAX_ASPECT_RATIO:
        return False

    rect_area = w * h
    fill_ratio = blob.pixels() / rect_area
    return fill_ratio >= MIN_FILL_RATIO


def add_without_duplicate(detections, candidate):
    """Suppress the same physical block found by overlapping thresholds."""
    for index in range(len(detections)):
        current = detections[index]
        if rect_iou(current["rect"], candidate["rect"]) >= OVERLAP_IOU:
            # Prefer the threshold producing more matched pixels per rectangle.
            if candidate["score"] > current["score"]:
                detections[index] = candidate
            return
    detections.append(candidate)


def detect_blocks(img):
    detections = []

    # Separate calls prevent different colors from being merged into one blob.
    for name, threshold, draw_color in COLORS:
        blobs = img.find_blobs(
            [threshold],
            roi=DETECT_ROI,
            pixels_threshold=MIN_PIXELS,
            area_threshold=MIN_RECT_AREA,
            merge=True,
            margin=2,
        )
        for blob in blobs:
            if not is_square_blob(blob):
                continue

            rect = blob.rect()
            score = blob.pixels() / (blob.w() * blob.h())
            add_without_duplicate(
                detections,
                {
                    "name": name,
                    "color": draw_color,
                    "rect": rect,
                    "cx": blob.cx(),
                    "cy": blob.cy(),
                    "score": score,
                },
            )

    return detections


def draw_detection(img, detection):
    x, y, w, h = detection["rect"]
    color = detection["color"]
    img.draw_rectangle((x, y, w, h), color=color, thickness=2)
    img.draw_cross(detection["cx"], detection["cy"], color=color, size=8, thickness=2)
    label_y = max(0, y - 18)
    img.draw_string_advanced(x, label_y, 14, detection["name"], color=color)


sensor = None

try:
    print("Starting K230 five-color square detector")

    sensor = Sensor(width=FRAME_WIDTH, height=FRAME_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=FRAME_WIDTH, height=FRAME_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)

    Display.init(
        Display.VIRT,
        width=FRAME_WIDTH,
        height=FRAME_HEIGHT,
        fps=DISPLAY_FPS,
        to_ide=True,
    )
    MediaManager.init()
    sensor.run()

    clock = time.clock()
    frame_count = 0

    while True:
        os.exitpoint()
        clock.tick()
        img = sensor.snapshot()
        detections = detect_blocks(img)

        for detection in detections:
            draw_detection(img, detection)

        frame_count += 1
        if frame_count % 10 == 0:
            summary = []
            for detection in detections:
                summary.append(
                    "%s:(%d,%d)" % (
                        detection["name"],
                        detection["cx"],
                        detection["cy"],
                    )
                )
            print("FPS=%.1f blocks=%d %s" % (clock.fps(), len(detections), " ".join(summary)))
            gc.collect()

        Display.show_image(img)

except KeyboardInterrupt:
    print("Stopped by user")
except BaseException as exc:
    print("Detector error: %s" % exc)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
