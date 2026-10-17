"""K230视觉热更新后的只读板上检查；不会重启/解锁/控制灯环/夹爪/机械臂。"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
from pathlib import Path
import re
import sys
import time

import serial
from upload_canmv_files import command

ROOT = Path(__file__).resolve().parents[1]
VISION_ROOT = ROOT.parent / "K230" / "_Color_Blocks"


def remote(port, source, marker="CHECK", timeout=8):
    response = command(port, source, timeout=timeout).decode("utf8", "replace")
    # 每个命令只解析自身标记行，不把后台日志当作协议结果。
    match = re.search(r"^" + re.escape(marker) + r"=\s*(.*)\r?$", response, re.M)
    if match is None:
        raise RuntimeError("板端未返回检查标记：" + response[-1200:])
    return ast.literal_eval(match.group(1).strip())


def state(port):
    return remote(port,
        "import sys,os; _check_dc=sys.modules.get('dummy_controller'); "
        "_check_vs=sys.modules.get('vision_service'); "
        "_check_st=_check_vs.get_service().status(log=False) if _check_vs is not None else {}; "
        "print('CHECK=',{'dummy_state':getattr(_check_dc.get_controller(),'state','UNKNOWN') "
        "if _check_dc is not None else None,"
        "'offline_running':'offline_motion_test.running' in os.listdir('/sdcard'),"
        "'gripper_open_on_start':__import__('config').GRIPPER_OPEN_ON_START,"
        "'vision':{k:_check_st.get(k) for k in ('state','thread_running','last_error','frames','fps')}}); "
        "del _check_dc,_check_vs,_check_st")


def sample_source(compact=False, install=False):
    if not compact:
        return ("import vision_service,color_detect; "
                "print('CHECK=',{'runtime':vision_service.get_service().status(log=False),"
                "'objects':color_detect.get_detections()})")
    # 在板端缩减再串口发送；仅PC端截断日志仍会占用UART/GIL，制造相机超时。
    source = '''def _check_vision_sample():
 import vision_service,color_detect
 def cut(obj,keys):
  return None if obj is None else {k:obj.get(k) for k in keys}
 runtime=vision_service.get_service().status(log=False)
 keys=('color','track_id','stable_state','fresh','is_partial','center_is_estimated','center_x','center_y','confidence','planning_ready','grasp_ready')
 output=cut(runtime,('state','last_error','fps','frames','detections','stable_state','target_fresh','observation_fresh','actuation_enabled','cube_pose','cube_pose_error'))
 output['target']=cut(runtime.get('target'),keys)
 output['observation_target']=cut(runtime.get('observation_target'),keys)
 if output['target'] is not None:
  output['target']['geometry']=cut(runtime['target'].get('geometry'),('base_mm','board_surface_mm','pose_quality_valid','joint_age_ms'))
 output['diagnostics']=cut(runtime.get('diagnostics'),('statistics_calls','raw_candidates','filtered_candidates','partial_candidates','partial_rescues','occluded_tracks','bottom_edge_tracks','rejections','heap_free_bytes','text_overlay'))
 objects=[cut(obj,keys+('bounding_box','visible_bounding_box','visible_center_x','visible_center_y','occlusion_reason','roi_truncated_sides','observation_age_ms','full_observation_age_ms','eligible_for_selection')) for obj in color_detect.get_detections()]
 print('CHECK=',{'runtime':output,'objects':objects})
_check_vision_sample()
del _check_vision_sample
'''
    if install:
        # 仅安装一个不保存帧数据的临时只读函数；后续每次发送短命令。
        # 大段REPL定义若每帧重传，会拖延视觉线程，造成采样本身的过期。
        source = source.rsplit("_check_vision_sample()\n", 1)[0] + "print('CHECK=',True)\n"
    return "exec(" + repr(source) + ")"


def controller_counters(port):
    return remote(port,
        "import dummy_controller as _check_dc; _check_c=_check_dc.get_controller(); "
        "print('CHECK=',{'state':_check_c.state,'requests':_check_c.stats_data.requests,"
        "'successes':_check_c.stats_data.successes,'failures':_check_c.stats_data.failures,"
        "'consecutive_failures':_check_c.stats_data.consecutive_failures,"
        "'authorization':_check_c.authorization_status(log=False)}); del _check_c,_check_dc")


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM11")
    parser.add_argument("--start", action="store_true", help="检查安全门后启动只读视觉，不改变夹爪")
    parser.add_argument("--samples", type=int, default=6)
    parser.add_argument("--interval", type=float, default=2)
    parser.add_argument("--stop-after", action="store_true", help="检查后安全停止视觉")
    parser.add_argument("--compact", action="store_true", help="板端仅发送关键字段，减少串口采样对实时性的干扰")
    args = parser.parse_args()
    if not 1 <= args.samples <= 60 or not .5 <= args.interval <= 10:
        parser.error("samples为1～60，interval为0.5～10秒")
    port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
    port.dtr = False
    port.rts = False
    port.port = args.port
    with port:
        initial = state(port)
        print("INITIAL", json.dumps(initial, ensure_ascii=False))
        files = {
            "config.py": VISION_ROOT / "config.py",
            "vision_pipeline.py": VISION_ROOT / "vision_pipeline.py",
            "npu_detector.py": VISION_ROOT / "npu_detector.py",
            "color_detect.py": VISION_ROOT / "color_detect.py",
            "vision_main.py": VISION_ROOT / "main.py",
            "vision_bridge.py": ROOT / "canmv" / "vision_bridge.py",
            "vision_geometry.py": ROOT / "canmv" / "vision_geometry.py",
            "marker_pose.py": ROOT / "canmv" / "marker_pose.py",
            "cube_pose_config.py": ROOT / "canmv" / "cube_pose_config.py",
            "cube_pose_app.py": ROOT / "canmv" / "cube_pose_app.py",
            "cube_pose_runtime.py": ROOT / "canmv" / "cube_pose_runtime.py",
        }
        for name, path in files.items():
            digest = hashlib.sha256(path.read_bytes()).digest()
            actual = remote(port,
                "import hashlib; _check_f=open('/sdcard/%s','rb'); "
                "print('CHECK=',list(hashlib.sha256(_check_f.read()).digest())); "
                "_check_f.close(); del _check_f" % name)
            if bytes(actual) != digest:
                raise RuntimeError("板端文件与当前项目不一致：" + name)
            print("SHA256_OK", name, digest.hex())
        if args.start:
            if (initial["dummy_state"] != "READY" or initial["offline_running"] or
                    initial["gripper_open_on_start"]):
                raise RuntimeError("READY/无脱机运行/不自动张开夹爪的安全前提未满足")
            started = remote(port,
                "import vision_service; print('CHECK=',vision_service.start())", timeout=15)
            if not started:
                raise RuntimeError("只读视觉未启动")
        before = controller_counters(port)
        print("COUNTERS_BEFORE", json.dumps(before, ensure_ascii=False))
        samples = []
        if args.compact:
            remote(port, sample_source(True, install=True))
        for _ in range(args.samples):
            time.sleep(args.interval)
            item = remote(port, "_check_vision_sample()" if args.compact else sample_source())
            samples.append(item)
            display = item
            if args.compact:
                runtime = item["runtime"]
                target = runtime.get("target") or {}
                geometry = target.get("geometry") or {}
                display = {
                    "state": runtime["state"], "fps": runtime.get("fps"),
                    "frames": runtime.get("frames"), "diagnostics": runtime.get("diagnostics"),
                    "cube_pose": runtime.get("cube_pose"),
                    "cube_pose_error": runtime.get("cube_pose_error"),
                    "selected_track": target.get("track_id"), "target_fresh": runtime.get("target_fresh"),
                    "base_mm": geometry.get("base_mm"), "board_mm": geometry.get("board_surface_mm"),
                    "pose_quality_valid": geometry.get("pose_quality_valid"),
                    "joint_age_ms": geometry.get("joint_age_ms"),
                    "planning_ready": target.get("planning_ready"), "grasp_ready": target.get("grasp_ready"),
                    "observation_target": runtime.get("observation_target"),
                    "actuation_enabled": runtime.get("actuation_enabled"),
                    "objects": [{key: obj.get(key) for key in
                        ("color", "track_id", "center_x", "center_y", "confidence",
                         "stable_state", "fresh", "eligible_for_selection", "jitter_rms_px",
                         "is_partial", "center_is_estimated", "bounding_box", "visible_bounding_box",
                         "occlusion_reason", "roi_truncated_sides", "observation_age_ms", "full_observation_age_ms")} for obj in item["objects"]],
                }
            print("SAMPLE", json.dumps(display, ensure_ascii=False))
            if item["runtime"]["state"] == "FAULT":
                if args.compact:
                    remote(port, "del _check_vision_sample; print('CHECK=',True)")
                raise RuntimeError("板上视觉FAULT：" + str(item["runtime"].get("last_error")))
        if args.compact:
            remote(port, "del _check_vision_sample; print('CHECK=',True)")
        after = controller_counters(port)
        print("COUNTERS_AFTER", json.dumps(after, ensure_ascii=False))
        print("SUMMARY", json.dumps({
            "samples": len(samples),
            "fps_samples": [s["runtime"].get("fps") for s in samples],
            "frame_counts": [s["runtime"].get("frames") for s in samples],
            "new_communication_failures": after["failures"] - before["failures"],
            "new_successes": after["successes"] - before["successes"],
            "selected_target_samples": sum(s["runtime"].get("target") is not None for s in samples),
            "sampled_track_ids": sorted({o["track_id"] for s in samples for o in s["objects"]}),
            "heap_free_bytes": [s["runtime"].get("diagnostics", {}).get("heap_free_bytes") for s in samples],
            "motion_authorization_unchanged": after["authorization"] == before["authorization"],
            "actuation_enabled": False,
            "physical_accuracy_acceptance": "not_measured",
        }, ensure_ascii=False))
        if args.stop_after:
            result = remote(port, "import vision_service; print('CHECK=',vision_service.stop(8000))", timeout=15)
            if not result:
                raise RuntimeError("视觉线程仍在停止中")


if __name__ == "__main__":
    main()
