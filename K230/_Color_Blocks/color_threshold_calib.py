# ============================================================
# K230 五色 LAB 现场标定
#
# 将 config.CALIBRATION_COLOR 设为目标颜色，把方块放满中央白框。
# 程序同时给出：
#   RAW_MINMAX     ROI 实际极值（便于观察高光/阴影）
#   ROBUST_RANGE   2%~98% 分位范围（抗少量噪声）
#   *_THRESHOLD    加容差后的建议阈值，可复制到 config.py
#   *_LAB_CENTER   ROI 平均 LAB，可复制到 config.py 用于颜色冲突评分
# ============================================================

import gc
import os
import time

import image
from media.sensor import *
from media.display import *
from media.media import *

import config


sensor = None
osd = None
display_initialized = False
media_initialized = False


def _clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def camera_init():
    global sensor, osd, display_initialized, media_initialized

    sensor = Sensor()
    sensor.reset()
    if config.ROTATE_180:
        sensor.set_hmirror(True)
        sensor.set_vflip(True)

    if config.LCD_ENABLED:
        sensor.set_framesize(width=config.LCD_W, height=config.LCD_H)
        sensor.set_pixformat(Sensor.YUV420SP)
        bind_info = sensor.bind_info()
        Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)
        Display.init(Display.ST7701,
                     width=config.LCD_W,
                     height=config.LCD_H,
                     to_ide=True,
                     osd_num=1)
        display_initialized = True

    sensor.set_framesize(width=config.PROC_W,
                         height=config.PROC_H,
                         chn=CAM_CHN_ID_2)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)

    MediaManager.init()
    media_initialized = True
    sensor.run()
    sensor.auto_exposure(config.AUTO_EXPOSURE)

    if config.LCD_ENABLED:
        osd = image.Image(config.LCD_W, config.LCD_H, image.ARGB8888)
        osd.clear()


def camera_deinit():
    global sensor, display_initialized, media_initialized

    if sensor is not None:
        try:
            sensor.stop()
        except Exception:
            pass
        sensor = None

    if display_initialized:
        try:
            Display.deinit()
        except Exception:
            pass
        display_initialized = False

    if media_initialized:
        try:
            MediaManager.deinit()
        except Exception:
            pass
        media_initialized = False

    gc.collect()


def _suggest_threshold(robust_range):
    l_margin = config.CALIBRATION_L_MARGIN
    ab_margin = config.CALIBRATION_AB_MARGIN
    return (
        _clamp(robust_range[0] - l_margin, 0, 100),
        _clamp(robust_range[1] + l_margin, 0, 100),
        _clamp(robust_range[2] - ab_margin, -128, 127),
        _clamp(robust_range[3] + ab_margin, -128, 127),
        _clamp(robust_range[4] - ab_margin, -128, 127),
        _clamp(robust_range[5] + ab_margin, -128, 127),
    )


def _draw_calibration(roi, robust_range, center, suggested):
    if not config.LCD_ENABLED:
        return

    osd.clear()
    sx = config.LCD_W / float(config.PROC_W)
    sy = config.LCD_H / float(config.PROC_H)
    lcd_roi = (int(roi[0] * sx), int(roi[1] * sy),
               int(roi[2] * sx), int(roi[3] * sy))

    osd.draw_rectangle(lcd_roi[0], lcd_roi[1], lcd_roi[2], lcd_roi[3],
                       color=(255, 255, 255), thickness=3)
    osd.draw_string_advanced(10, 10, 24,
                             "CALIBRATE: %s" % config.CALIBRATION_COLOR,
                             color=config.COLOR_DRAW[
                                 config.CALIBRATION_COLOR])
    osd.draw_string_advanced(10, 42, 20,
                             "L:%d..%d A:%d..%d B:%d..%d" %
                             robust_range,
                             color=(255, 255, 255))
    osd.draw_string_advanced(10, 70, 20,
                             "MEAN LAB: (%d,%d,%d)" % center,
                             color=(255, 255, 255))
    osd.draw_string_advanced(10, 98, 18,
                             "SUGGEST: (%d,%d,%d,%d,%d,%d)" %
                             suggested,
                             color=(0, 255, 0))
    osd.draw_string_advanced(10, 124, 18,
                             "Fill the white box with ONE block",
                             color=(255, 255, 255))
    Display.show_image(osd, x=0, y=0, layer=Display.LAYER_OSD0)


def _run_calibration():
    color_name = config.CALIBRATION_COLOR
    if color_name not in config.COLOR_THRESHOLDS:
        raise ValueError("invalid CALIBRATION_COLOR: %s" % color_name)

    camera_init()
    print("[CALIB] warmup %d frames; keep the ROI empty first" %
          config.WARMUP_FRAMES)
    for _ in range(config.WARMUP_FRAMES):
        img = sensor.snapshot(chn=CAM_CHN_ID_2)
        img = None

    if (config.AUTO_EXPOSURE and
            config.LOCK_EXPOSURE_AFTER_WARMUP):
        sensor.auto_exposure(False)

    size = min(config.CALIBRATION_ROI_SIZE,
               config.PROC_W, config.PROC_H)
    roi = ((config.PROC_W - size) // 2,
           (config.PROC_H - size) // 2,
           size, size)

    print("[CALIB] target=%s roi=%s" % (color_name, str(roi)))
    print("[CALIB] now fill the center box with the target block")

    last_print = time.ticks_ms()
    frame = 0
    while True:
        os.exitpoint()
        img = sensor.snapshot(chn=CAM_CHN_ID_2)

        hist = img.get_histogram(roi=roi)
        low = hist.get_percentile(config.CALIBRATION_LOW_PERCENTILE)
        high = hist.get_percentile(config.CALIBRATION_HIGH_PERCENTILE)
        stats = img.get_statistics(roi=roi)

        robust_range = (
            low.l_value(), high.l_value(),
            low.a_value(), high.a_value(),
            low.b_value(), high.b_value(),
        )
        raw_minmax = (
            stats.l_min(), stats.l_max(),
            stats.a_min(), stats.a_max(),
            stats.b_min(), stats.b_max(),
        )
        center = (stats.l_mean(), stats.a_mean(), stats.b_mean())
        suggested = _suggest_threshold(robust_range)

        _draw_calibration(roi, robust_range, center, suggested)

        now = time.ticks_ms()
        if time.ticks_diff(now, last_print) >= config.CALIBRATION_PRINT_MS:
            last_print = now
            print("[CALIB %s] RAW_MINMAX=%s ROBUST_RANGE=%s" %
                  (color_name, str(raw_minmax), str(robust_range)))
            print("%s_THRESHOLD = %s" %
                  (color_name, str(suggested)))
            print("%s_LAB_CENTER = %s" %
                  (color_name, str(center)))

        img = None
        hist = None
        stats = None
        frame += 1
        if frame % config.GC_EVERY == 0:
            gc.collect()


def main():
    try:
        os.exitpoint(os.EXITPOINT_ENABLE)
        _run_calibration()
    except KeyboardInterrupt:
        print("[CALIB] user stop")
    except BaseException as error:
        import sys
        print("[CALIB] fatal error:")
        sys.print_exception(error)
    finally:
        camera_deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)


if __name__ == "__main__":
    main()
