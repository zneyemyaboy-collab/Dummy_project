#!/usr/bin/env python3
"""Offline-only ID7 viewing diagnostic; never imports serial or hardware control."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'canmv'))
from dummy_kinematics import forward_kinematics, tool_point
from vision_geometry import CAMERA_MATRIX, DIST_COEFFS, T_BASE_BOARD, T_WRIST_CAMERA


Q0 = np.array([8.583328, 53.43886, 48.90121, 2.751609, 45.86822, 1.188281])
SESSION = json.loads((ROOT / 'calibration_data/gripper_tcp/session.json').read_text(encoding='utf8'))
OFFSET = np.array(SESSION['tool_grasp_offset_tool_mm'])
BOARD = np.array(T_BASE_BOARD)
CAM = np.array(T_WRIST_CAMERA)
K = np.array(CAMERA_MATRIX)
MOVING = [0, 2, 4]


def geometry(q):
    fk = forward_kinematics(q.tolist())
    grasp = np.array(tool_point(fk['position_mm'], fk['rotation_matrix'], OFFSET))
    tip = np.array(tool_point(fk['position_mm'], fk['rotation_matrix'], OFFSET + [0, 0, 15]))
    camera = np.array(fk['T_base_wrist_before_j6']) @ CAM
    return fk, grasp, tip, camera


def project(camera, board_point):
    point = np.linalg.inv(camera) @ BOARD @ np.r_[board_point, 1]
    xy = point[:2] / point[2]
    radius2 = np.sum(xy**2)
    xy *= 1 + DIST_COEFFS[0]*radius2 + DIST_COEFFS[1]*radius2**2
    uv = K @ np.r_[xy, 1]
    return uv[:2], point[2]


def summarize(q, start):
    fk, grasp, tip, camera = geometry(q)
    center, depth = project(camera, [91, 53, -25])
    corners = np.array([project(camera, [x, y, z])[0]
                        for x in [78.5, 103.5] for y in [40.5, 65.5] for z in [-25, 0]])
    board_tip = np.linalg.inv(BOARD) @ np.r_[tip, 1]
    board_camera = np.linalg.inv(BOARD) @ np.r_[camera[:3,3], 1]
    start_grasp = geometry(start)[1]
    return {
        'q_deg': q.tolist(),
        'delta_deg': (q-start).tolist(),
        'firmware_tcp_base_mm': fk['position_mm'],
        'actual_gripper_tcp_base_mm_model': grasp.tolist(),
        'gripper_tcp_height_change_mm_model': float(grasp[2]-start_grasp[2]),
        'gripper_tcp_xy_travel_mm_model': float(np.linalg.norm(grasp[:2]-start_grasp[:2])),
        'expected_top_center_pixel': center.tolist(),
        'cube_depth_mm_model': float(depth),
        'cube_bounds_pixel_model': [*corners.min(axis=0).tolist(), *corners.max(axis=0).tolist()],
        'assumed_fingertip_board_clearance_mm_model': float(-board_tip[2]),
        'camera_board_clearance_mm_model': float(-board_camera[2]),
        'complete_collision_clearance_verified': False,
        'gripper_tcp_offset_accepted': False,
        'execution_allowed': False,
    }


def solve_dual_z_path(start, pixel_target, max_segment_deg=0.5):
    """Both TCP Z targets constant; outputs only a numerical preview path."""
    start = np.asarray(start,dtype=float)
    move = [0,1,2,4]
    fw0, g0, _, cam0 = geometry(start)
    uv0,_ = project(cam0,[91,53,-25])
    uv1 = np.asarray(pixel_target,dtype=float)
    previous = start.copy()
    progress = 0.0
    step = 0.08
    waypoints=[]
    z_fw = fw0['position_mm'][2]
    while progress < 1-1e-12:
        new_progress=min(1.0,progress+step)
        target_uv = uv0 + (uv1-uv0)*new_progress
        def residual(values):
            q=start.copy();q[move]=values
            fk,g,_,camera=geometry(q)
            uv,_=project(camera,[91,53,-25])
            return np.r_[fk['position_mm'][2]-z_fw,g[2]-g0[2],(uv-target_uv)/5]
        solved=least_squares(residual,previous[move],
                             bounds=(start[move]-20,start[move]+20),
                             xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=2000)
        trial=start.copy();trial[move]=solved.x
        if not solved.success or np.linalg.norm(solved.fun)>1e-5:
            raise ValueError('Dual Z IK failed')
        if np.max(abs(trial-previous))>max_segment_deg:
            step/=2
            if step<1e-4:
                raise ValueError('Step too small')
            continue
        if len(waypoints)>160:
            raise ValueError('Too many waypoints')
        waypoints.append(trial.tolist())
        progress=new_progress;previous=trial
    path_samples=[]
    previous=start.copy()
    for waypoint in waypoints:
        trial=np.asarray(waypoint)
        path_samples.extend(geometry(previous+(trial-previous)*t) for t in np.linspace(0,1,21))
        previous=trial
    def board_coords(point):
        return (np.linalg.inv(BOARD) @ np.r_[point,1])[:3]
    bounds_lo=np.array([78.5,40.5,-25])
    bounds_hi=np.array([103.5,65.5,0])
    def point_cube_distance(point):
        board_point=board_coords(point)
        closest=np.maximum(bounds_lo,np.minimum(board_point,bounds_hi))
        return float(np.linalg.norm(board_point-closest))
    cube_top_base=(BOARD @ [91,53,-25,1])[:3]
    return {
        'schema_version':1,
        'task':'fixed_base_z_observation_id7_yellow_25mm',
        'mode':'offline_preview_only',
        'start_joints_deg':start.tolist(),
        'held_axes':[4,6],
        'pixel_target':uv1.tolist(),
        'constant_firmware_tcp_z_mm':float(z_fw),
        'constant_provisional_gripper_tcp_z_mm':float(g0[2]),
        'tool_grasp_offset_tool_mm':OFFSET.tolist(),
        'waypoints':waypoints,
        'target_summary':summarize(previous,start),
        'max_interpolated_firmware_tcp_z_error_mm_model':float(max(abs(s[0]['position_mm'][2]-z_fw) for s in path_samples)),
        'max_interpolated_provisional_gripper_tcp_z_error_mm_model':float(max(abs(s[1][2]-g0[2]) for s in path_samples)),
        'max_joint_segment_deg':float(max(np.max(abs(np.array(v)-np.array(a))) for a,v in zip([start.tolist()]+waypoints[:-1],waypoints))),
        'minimum_assumed_fingertip_board_clearance_mm_model':float(min(-(np.linalg.inv(BOARD)@np.r_[s[2],1])[2] for s in path_samples)),
        'minimum_camera_board_clearance_mm_model':float(min(-(np.linalg.inv(BOARD)@np.r_[s[3][:3,3],1])[2] for s in path_samples)),
        'minimum_assumed_fingertip_point_to_cube_distance_mm_model':float(min(point_cube_distance(s[2]) for s in path_samples)),
        'minimum_grasp_center_point_to_cube_distance_mm_model':float(min(point_cube_distance(s[1]) for s in path_samples)),
        'minimum_camera_origin_point_to_cube_distance_mm_model':float(min(point_cube_distance(s[3][:3,3]) for s in path_samples)),
        'camera_to_cube_top_center_distance_mm_model_range':[
            float(min(np.linalg.norm(s[3][:3,3]-cube_top_base) for s in path_samples)),
            float(max(np.linalg.norm(s[3][:3,3]-cube_top_base) for s in path_samples))],
        'nominal_cube_bounds_board_mm':[*bounds_lo.tolist(),*bounds_hi.tolist()],
        'complete_collision_clearance_verified':False,
        'gripper_tcp_offset_accepted':False,
        'execution_allowed':False,
        'hardware_commands_sent':False,
        'automatic_grasp_enabled':False,
        'gripper_open_close_commands_included':False,
        'reboot_or_motor_enable_changes_included':False,
        'j2_stall_recovery_or_current_change_included':False,
        'assumed_fingertip_extension_beyond_grasp_center_mm':15.0,
        'frame_convention':'formal_400x240_180deg_preprocessed_image',
        'limitations':[
            'Both Z constraints are mathematical model constraints, not proof of physical exactness.',
            'Gripper offset provisional; only one fit pose and one independent check, axial measurement discrepancy unresolved.',
            'Point clearances are not full gripper, finger, camera, cable, arm or self-collision clearances.',
            'Nominal ID7 center and cube pose depend on operator placement; camera projection is only a preview.',
            'Current gripper opening 2000us changes finger envelope; full measured envelope is unavailable.',
            'Realtime feedback and separate main-agent in-scope safety review are required before any motion.',
        ],
    }


def main():
    g0 = geometry(Q0)[1]
    result = {'start': summarize(Q0,Q0), 'candidates': []}
    # Fixed J2 avoids commanding the weak shoulder; J4/J6 are also unchanged.
    bounds=(Q0[MOVING]-15, Q0[MOVING]+15)
    for target_uv in [[150,190], [150,180], [150,170], [150,160], [170,160], [200,150]]:
        def residual(values):
            q = Q0.copy(); q[MOVING] = values
            _, g, _, camera = geometry(q)
            uv,_ = project(camera, [91,53,-25])
            return np.r_[(g[2]-g0[2]), (uv-np.array(target_uv))/5]
        opt = least_squares(residual, Q0[MOVING], bounds=bounds,
                            xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=1000)
        q = Q0.copy();q[MOVING]=opt.x
        data = summarize(q,Q0)
        data['pixel_target'] = target_uv
        data['residual_norm'] = float(np.linalg.norm(opt.fun))
        data['solve_success'] = bool(opt.success and np.linalg.norm(opt.fun)<1e-3)
        # Analyze raw joint interpolation, not just endpoint equal Z.
        samples=np.array([geometry(Q0+(q-Q0)*t)[1] for t in np.linspace(0,1,101)])
        data['single_movej_max_intermediate_tcp_z_error_mm_model'] = float(np.max(np.abs(samples[:,2]-g0[2])))
        result['candidates'].append(data)
    result['dual_z_candidates'] = []
    move_dual = [0,1,2,4]
    fk0 = geometry(Q0)[0]
    z_fw0 = fk0['position_mm'][2]
    for target_uv in [[150,190], [150,180], [150,170], [150,160], [170,160], [200,150]]:
        def dual_residual(values):
            q = Q0.copy(); q[move_dual] = values
            fk, g, _, camera = geometry(q)
            uv,_ = project(camera, [91,53,-25])
            return np.r_[g[2]-g0[2], fk['position_mm'][2]-z_fw0,
                         (uv-np.array(target_uv))/5]
        opt = least_squares(dual_residual,Q0[move_dual],
                            bounds=(Q0[move_dual]-15,Q0[move_dual]+15),
                            xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=2000)
        q = Q0.copy();q[move_dual]=opt.x
        data=summarize(q,Q0)
        data['pixel_target']=target_uv
        data['residual_norm']=float(np.linalg.norm(opt.fun))
        data['solve_success']=bool(opt.success and np.linalg.norm(opt.fun)<1e-3)
        samples=[geometry(Q0+(q-Q0)*t) for t in np.linspace(0,1,101)]
        data['single_movej_max_intermediate_gripper_tcp_z_error_mm_model']=float(max(abs(s[1][2]-g0[2]) for s in samples))
        data['single_movej_max_intermediate_firmware_tcp_z_error_mm_model']=float(max(abs(s[0]['position_mm'][2]-z_fw0) for s in samples))
        result['dual_z_candidates'].append(data)
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
