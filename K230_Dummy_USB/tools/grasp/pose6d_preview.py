"""Read-only 6D grasp geometry preview. Never produces an executable motion.

Run from K230_Dummy_USB: python -m tools.grasp.pose6d_preview --port COM11
Replay saved evidence: python -m tools.grasp.pose6d_preview --input capture.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from canmv import cube_pose_config as cfg
from tools.grasp.cube_localization import MODEL_PATH, _camera_transform, fit_cube
from tools.grasp.tool_tcp import DEFAULT_CONFIG, load_active_gripper_tcp, firmware_origin_for_tcp_target
from tools.calibration.dummy_fk import forward_kinematics

ROOT = Path(__file__).resolve().parents[2]
MAX_AGE_MS = 250
MIN_SAMPLES = 5


def rigid(value):
    t = np.asarray(value, float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
            not np.allclose(t[3], [0, 0, 0, 1], atol=1e-6) or
            not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=2e-4) or
            abs(np.linalg.det(t[:3, :3]) - 1) > 2e-4):
        raise ValueError("位姿必须是有效的刚体变换")
    return t


def vector(value, count):
    x = np.asarray(value, float)
    if x.shape != (count,) or not np.isfinite(x).all():
        raise ValueError("数值缺失、维度错误或非有限值")
    return x


def checked_sample(sample):
    pose = sample.get("pose") or {}
    if (sample.get("vision_state") != "RUNNING" or sample.get("dummy_state") != "READY" or
            pose.get("valid") is not True or pose.get("state") != "FOUND" or
            pose.get("coordinate_frame") != "CAM" or pose.get("unit") != "mm" or
            pose.get("tag_id") != cfg.TAG_ID or sample.get("cube_pose_error")):
        raise ValueError("视觉、连接或 6D 状态不满足预览条件")
    timing = vector([sample.get("pose_age_ms"), sample.get("joint_window_ms"),
                     sample.get("joint_pose_skew_ms")], 3)
    if np.any(timing < 0) or np.any(timing > MAX_AGE_MS):
        raise ValueError("位姿过期或关节采样与图像相隔超过 250 ms")
    error, ratio = vector([pose.get("reproj_err_px"), pose.get("ambiguity_ratio")], 2)
    if error < 0 or error > cfg.MAX_REPROJ_ERR_PX or ratio < cfg.AMBIGUITY_RATIO_MIN:
        raise ValueError("重投影误差或双解歧义未通过")
    joints = vector(sample.get("joints_deg"), 6)
    t = rigid(pose.get("T_camera_cube"))
    if t[2, 3] <= 0:
        raise ValueError("方块位于相机后方")
    if not isinstance(pose.get("frame_id"), int) or not isinstance(pose.get("ticks_ms"), int):
        raise ValueError("缺少图像帧编号或时间戳")
    return t, joints


def compare_legacy(sample, top_camera, top_board, joints, model, model_path):
    """A projected-point association is only a hypothesis, never object identity."""
    k = np.asarray(model["camera_matrix"])
    x, y = top_camera[:2] / top_camera[2]
    k1, k2 = model["dist_coeffs"][:2]
    r2 = x*x + y*y
    scale = 1 + k1*r2 + k2*r2*r2
    pixel = np.array([k[0, 0]*x*scale+k[0, 2], k[1, 1]*y*scale+k[1, 2]])
    candidates = []
    for obj in sample.get("color_targets", []):
        if (obj.get("last_observed_timestamp_ms") != sample["pose"]["ticks_ms"] or
                obj.get("stable_state") != "TRACK" or obj.get("fresh") is not True or
                obj.get("is_partial") is not False or obj.get("quality_verified") is not True or
                obj.get("eligible_for_selection") is not True):
            continue
        box = obj.get("bounding_box") or [obj.get(key) for key in ("x", "y", "w", "h")]
        try:
            bx, by, w, h = vector(box, 4)
        except (ValueError, TypeError):
            continue
        if w > 0 and h > 0 and bx <= pixel[0] <= bx+w and by <= pixel[1] <= by+h:
            candidates.append(obj)
    result = {"available": False, "tag_top_pixel": pixel.tolist(),
              "identity_confirmed": False}
    if len(candidates) != 1:
        result["reason"] = "无唯一同帧、完整且覆盖码中心的颜色目标；不比较其他物块"
        return result
    try:
        fit = fit_cube(candidates[0], joints, model_path=model_path)
    except ValueError as error:
        result["reason"] = str(error)
        return result
    result.update(available=True, association="projected_top_inside_one_bbox_only",
                  color=candidates[0].get("color"), track_id=candidates[0].get("track_id"),
                  legacy_fit=fit, top_delta_board_mm=(top_board-np.array(fit["board_top_center_mm"])).tolist())
    return result


def build_preview(samples, *, model_path=MODEL_PATH, tcp_path=DEFAULT_CONFIG):
    report = {"schema_version": 1, "mode": "pose6d_geometry_preview_only",
              "preview_valid": False, "execution_allowed": False, "actuation_enabled": False,
              "exposure_synchronized": False, "sample_count": len(samples),
              "block_reasons": [], "execution_block_reasons": [
                  "仅几何预览，未求解 IK 或验证碰撞路径",
                  "夹爪闭合轴到工具坐标系的映射未标定",
                  "6D 到基座的绝对位置与姿态精度尚未实物验收"]}
    try:
        if len(samples) < MIN_SAMPLES:
            raise ValueError("至少需要 5 个不同帧的静止样本")
        if cfg.MARKER_FACE != '+Z' or not 0 < cfg.CUBE_SIZE_MM <= 200:
            raise ValueError("当前预览仅适用已确认的 Cube +Z 贴码面和有效方块尺寸")
        model = json.loads(Path(model_path).read_text(encoding="utf-8"))
        if (model.get("status") != "accepted_for_read_only_projection" or
                model.get("model") != "effective_camera_mount_pose_linear_in_j5" or
                model.get("image", {}).get("width") != 400 or
                model.get("image", {}).get("height") != 240 or
                model.get("image", {}).get("rotate_180") is not True):
            raise ValueError("相机模型或图像坐标约定未通过检查")
        board = rigid(model["T_base_board"])
        rigid(model["T_wrist_camera_at_j5_60"])
        checked = [checked_sample(sample) for sample in samples]
        ids = [sample["pose"]["frame_id"] for sample in samples]
        if any(b <= a for a, b in zip(ids, ids[1:])):
            raise ValueError("图像帧重复或倒序，不能当作连续稳定证据")
        if len({sample['pose']['ticks_ms'] for sample in samples}) != len(samples):
            raise ValueError("图像时间戳重复，不能当作独立帧")
        joint_rows = np.array([s["joints_deg"] for s in samples])
        if np.ptp(joint_rows, axis=0).max() > .15:
            raise ValueError("整个采样窗口内机械臂角度变化超过 0.15 度")
        bases = [rigid(_camera_transform(j, model) @ t) for t, j in checked]
        span = float(np.max(np.linalg.norm(np.array([t[:3, 3] for t in bases])[:, None] -
                                          np.array([t[:3, 3] for t in bases])[None, :], axis=2)))
        angle = max(float(np.degrees(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()))
                    for a in bases for b in bases)
        report["stability"] = {"position_span_mm": span, "rotation_span_deg": angle,
                               "joint_span_deg": float(np.ptp(joint_rows, axis=0).max())}
        if (np.any(joint_rows < [-170, -75, 35, -180, -120, -720]) or
                np.any(joint_rows > [170, 90, 180, 180, 120, 720])):
            report['execution_block_reasons'].append("当前关节反馈超出抓取软件限位；仅保留几何诊断")
        if span > 2 or angle > 3:
            raise ValueError("方块稳定性未通过：位移跨度须≤2 mm、转角跨度须≤3 度")
        t = bases[-1]  # keep one measured rigid pose; never average Euler angles
        cam, joints = checked[-1]
        cube_board = rigid(np.linalg.inv(board) @ t)
        half = float(cfg.CUBE_SIZE_MM) / 2
        normal = t[:3, 2]
        up = -board[:3, 2]  # board +Z points into the table
        top = t[:3, 3] + half * normal
        top_board = (np.linalg.inv(board) @ np.r_[top, 1])[:3]
        top_camera = cam[:3, 3] + half * cam[:3, 2]
        tilt = float(np.degrees(np.arccos(np.clip(np.dot(normal, up), -1, 1))))
        local_corners = np.array([[x, y, z, 1] for x in (-half, half)
                                  for y in (-half, half) for z in (-half, half)])
        corners = (cube_board @ local_corners.T).T[:, :3]
        # Preserve the existing grasp's +1 mm over the top as a proposal only.
        grasp = top + 1.0 * normal
        pregrasp = top + 60.0 * up
        if tilt > 15:
            report["execution_block_reasons"].append("标记面倾角超过 15 度，顶抓方案需重新设计")
        if corners[:, 2].max() > 2:
            report["execution_block_reasons"].append("估计方块包络穿过板面，需复核模型或现场摆位")
        if (corners[:, :2].min(axis=0) < [0, 0]).any() or (corners[:, :2].max(axis=0) > [182, 220]).any():
            report["execution_block_reasons"].append("方块包络超出标定板范围")
        candidates = []
        for axis in (0, 1):
            closing = t[:3, axis]
            approach = -normal
            lateral = np.cross(approach, closing)
            rotation = np.column_stack((closing, lateral, approach))
            g = np.eye(4); g[:3, :3] = rotation; g[:3, 3] = grasp
            direction_board = board[:3, :3].T @ closing
            yaw = float(np.degrees(np.arctan2(direction_board[1], direction_board[0])) % 180)
            candidates.append({"cube_axis": "XY"[axis], "closing_axis_base": closing.tolist(),
                               "closing_yaw_board_deg_mod180": yaw,
                               "T_base_grasp_frame": g.tolist(),
                               "frame_definition": "X=closing, Z=approach; NOT calibrated tool frame"})
        tcp = load_active_gripper_tcp(tcp_path, allow_blocked=True)
        if tcp.get("status") != "active" or tcp.get("safety", {}).get("automatic_motion_forbidden") is not False:
            report["execution_block_reasons"].append("当前夹爪 TCP 仍标记为碰板后未重新验收")
        tool_rotation = np.asarray(forward_kinematics(joints)["T_base_tcp"])[:3, :3]
        flange = firmware_origin_for_tcp_target(grasp, tool_rotation, tcp["gripper_tcp_offset_tool_mm"])
        report.update(preview_valid=True, tag_id=cfg.TAG_ID, cube_size_mm=cfg.CUBE_SIZE_MM,
                      T_base_cube=t.tolist(), T_board_cube=cube_board.tolist(),
                      cube_center_base_mm=t[:3, 3].tolist(), top_base_mm=top.tolist(),
                      top_board_mm=top_board.tolist(), top_height_mm=float(-top_board[2]),
                      bottom_center_height_mm=float(-(cube_board[:3, 3]-half*cube_board[:3, 2])[2]),
                      estimated_support_height_mm=float(-corners[:, 2].max()), tilt_deg=tilt,
                      proposed_grasp_center_base_mm=grasp.tolist(), pregrasp_base_mm=pregrasp.tolist(),
                      grasp_offset_above_marked_face_mm=1.0, pregrasp_above_top_mm=60.0,
                      candidates=candidates,
                      tcp_reference={"config_status": tcp["status"],
                                     "orientation_source": "current_tool_orientation_only_not_candidate",
                                     "firmware_origin_base_mm": flange.tolist(),
                                     "offset_applied_once_mm": tcp["gripper_tcp_offset_tool_mm"]},
                      legacy_comparison=compare_legacy(samples[-1], top_camera, top_board, joints, model, model_path),
                      calibration_sha256={str(p): hashlib.sha256(Path(p).read_bytes()).hexdigest()
                                          for p in (model_path, tcp_path, Path(cfg.__file__))})
    except (ValueError, TypeError, KeyError, OSError) as error:
        report["block_reasons"].append(str(error))
    return report


# This temporary function timestamps a fresh six-joint read and a Vision snapshot.
# Static checks span five samples; sequential feedback is not exposure synchronized.
# No reset, movement, authorization change, or Vision lifecycle call is sent.
SAMPLE_SOURCE = '''def _pose6d_preview_sample():
 import time,sys
 import dummy_controller as dc
 vs=sys.modules.get('vision_service')
 if vs is None or vs.get_service().status(log=False).get('state')!='RUNNING':
  raise RuntimeError('Vision must already be RUNNING')
 if dc.get_controller().state!='READY':
  raise RuntimeError('Dummy must be READY')
 t0=time.ticks_ms()
 q=dc.joint_angles(True,60)
 t1=time.ticks_ms()
 st=vs.get_service().status(log=False)
 t2=time.ticks_ms()
 pose=st.get('cube_pose') or {}
 stamp=pose.get('ticks_ms',t0)
 targets=[]
 for key in ('target','observation_target'):
  obj=st.get(key)
  if obj and not any(x.get('track_id')==obj.get('track_id') for x in targets):
   keys=('color','track_id','stable_state','fresh','is_partial','quality_verified','eligible_for_selection','last_observed_timestamp_ms','bounding_box','x','y','w','h','geometry')
   targets.append({k:obj.get(k) for k in keys})
 print('POSE6D_SAMPLE=',{'pose':pose,'vision_state':st.get('state'),'cube_pose_error':st.get('cube_pose_error'),'dummy_state':dc.get_controller().state,'joints_deg':q,'pose_age_ms':time.ticks_diff(t2,stamp),'joint_window_ms':time.ticks_diff(t1,t0),'joint_pose_skew_ms':max(abs(time.ticks_diff(t0,stamp)),abs(time.ticks_diff(t1,stamp))),'color_targets':targets})
'''


def capture(port_name):
    import ast
    import re
    import serial
    from tools.upload_canmv_files import command
    port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
    port.dtr = False; port.rts = False; port.port = port_name
    rows = []
    with port:
        # Refuse calibration mismatches before interpreting physical coordinates.
        for local, name in [(ROOT / 'canmv' / 'cube_pose_config.py', 'cube_pose_config.py'),
                            (ROOT / 'canmv' / 'vision_geometry.py', 'vision_geometry.py')]:
            reply = command(port, "import hashlib; _p6f=open('/sdcard/%s','rb'); print('POSE6D_HASH=',list(hashlib.sha256(_p6f.read()).digest())); _p6f.close(); del _p6f" % name).decode('utf-8','replace')
            match = re.search(r'^POSE6D_HASH=\s*(.+)\r?$', reply, re.M)
            if match is None or bytes(ast.literal_eval(match[1].strip())) != hashlib.sha256(local.read_bytes()).digest():
                raise ValueError('板端配置与当前项目不一致：' + name)
        try:
            command(port, 'exec(' + ascii(SAMPLE_SOURCE) + ')')
            for _ in range(MIN_SAMPLES):
                reply = command(port, '_pose6d_preview_sample()', timeout=10).decode('utf-8', 'replace')
                match = re.search(r'^POSE6D_SAMPLE=\s*(.+)\r?$', reply, re.M)
                if match is None:
                    raise ValueError('板端未返回预览采样')
                rows.append(ast.literal_eval(match[1].strip()))
                time.sleep(.3)
        finally:
            command(port, "globals().pop('_pose6d_preview_sample',None)")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--port')
    source.add_argument('--input', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    output = args.output or ROOT / 'calibration_data' / 'grasp_runs' / ('pose6d_preview_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.json')
    rows = []
    try:
        rows = capture(args.port) if args.port else json.loads(args.input.read_text(encoding='utf-8'))['samples']
        report = build_preview(rows)
    except (ValueError, RuntimeError, OSError) as error:
        report = {'preview_valid': False, 'execution_allowed': False, 'actuation_enabled': False,
                  'block_reasons': [str(error)]}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps({'captured_at': datetime.now(timezone.utc).isoformat(),
                                  'source': 'live' if args.port else str(args.input),
                                  'samples': rows, 'preview': report}, ensure_ascii=False, indent=2), encoding='utf-8')
    if report['preview_valid']:
        print('6D preview: center Base(mm)=' + str([round(x, 2) for x in report['cube_center_base_mm']]))
        print('top height=%.2f mm; bottom center=%.2f mm; lowest corner=%.2f mm; tilt=%.2f deg' %
              (report['top_height_mm'], report['bottom_center_height_mm'],
               report['estimated_support_height_mm'], report['tilt_deg']))
        print('closing yaw candidates(deg)=' + str([round(x['closing_yaw_board_deg_mod180'], 2) for x in report['candidates']]))
        print('execution blocks: ' + '; '.join(report['execution_block_reasons']))
    else:
        print('6D preview unavailable: ' + '; '.join(report['block_reasons']))
    print('execution_allowed=False; saved=' + str(output))
    return 0 if report['preview_valid'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
