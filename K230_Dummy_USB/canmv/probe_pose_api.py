"""只读探测当前 CanMV 固件的位姿 API 和真实 400x240 帧。

手动在 K230 REPL 执行 ``import probe_pose_api; probe_pose_api.main()``。
运行前须停止现有视觉服务；本文件不导入机器人/夹爪控制模块，
不保存图片，不修改已有配置。请让标定板上的 AprilTag 进入视野。
"""

import gc
import os
import time


def _value(obj, name):
    try:
        item = getattr(obj, name)
        return item() if callable(item) else item
    except Exception as error:
        return "ERROR:%s" % repr(error)


def _names(obj, needles):
    try:
        return [name for name in dir(obj)
                if any(needle in name.lower() for needle in needles)]
    except Exception as error:
        return "ERROR:%s" % repr(error)


def _ticks_ms():
    return time.ticks_ms() if hasattr(time, "ticks_ms") else int(time.time() * 1000)


def _elapsed_ms(start):
    now = _ticks_ms()
    return time.ticks_diff(now, start) if hasattr(time, "ticks_diff") else now - start


def _probe_module(name, needles):
    try:
        module = __import__(name)
        print("POSE_PROBE,module,%s,YES,names=%s" %
              (name, _names(module, needles)))
        return module
    except Exception as error:
        print("POSE_PROBE,module,%s,NO,%s" % (name, repr(error)))
        return None


def _print_tag(tag):
    print("POSE_PROBE,tag,id=%s,family=%s,rect=%s" %
          (_value(tag, "id"), _value(tag, "family"), _value(tag, "rect")))
    corners = _value(tag, "corners")
    print("POSE_PROBE,corners,raw=%s" % repr(corners))
    if isinstance(corners, (list, tuple)):
        for index, point in enumerate(corners):
            try:
                print("POSE_PROBE,corner,%d,x=%s,y=%s,types=%s/%s" %
                      (index, point[0], point[1],
                       type(point[0]).__name__, type(point[1]).__name__))
            except Exception as error:
                print("POSE_PROBE,corner,%d,error=%s" % (index, repr(error)))
    print("POSE_PROBE,tag_fields,%s" %
          _names(tag, ("corner", "trans", "rotat", "pose", "margin", "hamming")))
    for name in ("x_translation", "y_translation", "z_translation",
                 "x_rotation", "y_rotation", "z_rotation", "rotation"):
        print("POSE_PROBE,native_pose,%s=%s" % (name, _value(tag, name)))
    print("POSE_PROBE,native_pose_note,raw firmware values; axes and units NOT validated")


def _find_tags(frame, family, intrinsics):
    kwargs = {"families": family}
    if intrinsics is not None:
        kwargs.update(fx=intrinsics[0][0], fy=intrinsics[1][1],
                      cx=intrinsics[0][2], cy=intrinsics[1][2])
    try:
        return frame.find_apriltags(**kwargs), None
    except Exception as error:
        # Some firmware builds detect tags but reject the optional pose kwargs.
        # Keep testing corner detection instead of mistaking this for no tags.
        try:
            return frame.find_apriltags(families=family), "pose_kwargs:%s" % repr(error)
        except Exception as plain_error:
            return [], "pose_kwargs:%s; plain:%s" % (repr(error), repr(plain_error))


def main(frames=8):
    """采集并探测；即使识别失败也释放 Sensor/Display/Media。"""
    print("POSE_PROBE,begin")
    print("POSE_PROBE,uname,%s" % repr(os.uname()))
    import image
    print("POSE_PROBE,image_api,%s" %
          _names(image, ("aruco", "apriltag", "pnp", "homograph", "affine")))
    print("POSE_PROBE,Image_api,%s" %
          _names(image.Image, ("aruco", "apriltag", "pnp", "homograph",
                               "affine", "grayscale")))
    print("POSE_PROBE,families,%s" %
          [(name, getattr(image, name, None)) for name in
           ("TAG16H5", "TAG25H9", "TAG36H11", "ARTOOLKIT")])
    for name in ("cv_lite", "cv2", "aruco", "ulab"):
        _probe_module(name, ("aruco", "apriltag", "pnp", "homograph",
                             "affine", "corner", "undistort"))
    try:
        from ulab import numpy as np
        print("POSE_PROBE,ulab_numpy,YES,linalg=%s" %
              _names(getattr(np, "linalg", None),
                     ("inv", "det", "eig", "chol", "svd", "solve")))
    except Exception as error:
        print("POSE_PROBE,ulab_numpy,NO,%s" % repr(error))

    detector = None
    try:
        # ColorDetector 只复用已验证的相机/显示初始化及释放逻辑。
        # 不调用 color_detect.main 或 vision_main，避免启动视觉桥/机器人。
        import config
        if (config.PROC_W, config.PROC_H, config.ROTATE_180) != (400, 240, True):
            raise RuntimeError("识别通道不是已标定的 400x240 / 旋转180度")
        from color_detect import ColorDetector
        from vision_geometry import CAMERA_MATRIX
        detector = ColorDetector()
        detector.warmup(3)
        family = getattr(image, "TAG36H11", None)
        if family is None:
            print("POSE_PROBE,detect,SKIP,TAG36H11 constant missing")
            return
        rgb_times = []
        gray_times = []
        found = False
        for index in range(max(1, int(frames))):
            frame = detector.snapshot()
            start = _ticks_ms()
            tags, error = _find_tags(frame, family, CAMERA_MATRIX)
            elapsed = _elapsed_ms(start)
            rgb_times.append(elapsed)
            print("POSE_PROBE,rgb565,frame=%d,ms=%d,tags=%d,error=%s" %
                  (index, elapsed, len(tags), error))
            if tags and not found:
                _print_tag(tags[0])
                found = True
            if index < 3 and hasattr(frame, "to_grayscale"):
                try:
                    try:
                        gray = frame.to_grayscale(copy=True)
                    except TypeError:
                        gray = frame.to_grayscale()
                    if gray is None:
                        gray = frame
                    start = _ticks_ms()
                    gray_tags, gray_error = _find_tags(gray, family, CAMERA_MATRIX)
                    gray_elapsed = _elapsed_ms(start)
                    gray_times.append(gray_elapsed)
                    print("POSE_PROBE,gray,frame=%d,ms=%d,tags=%d,error=%s" %
                          (index, gray_elapsed, len(gray_tags), gray_error))
                    gray = None
                except Exception as error:
                    print("POSE_PROBE,gray,UNAVAILABLE,%s" % repr(error))
            frame = None
        print("POSE_PROBE,summary,rgb_mean_ms=%.1f,gray_mean_ms=%s,found=%s" %
              (sum(rgb_times) / len(rgb_times),
               "%.1f" % (sum(gray_times) / len(gray_times)) if gray_times else "NA",
               found))
        if not found:
            print("POSE_PROBE,action,show an AprilTag 36h11 from the calibration board and rerun")
    except BaseException as error:
        print("POSE_PROBE,error,%s:%s" % (type(error).__name__, str(error)))
        raise
    finally:
        if detector is not None:
            detector.deinit()
        gc.collect()
        print("POSE_PROBE,end,resources_released")


if __name__ == "__main__":
    main()
