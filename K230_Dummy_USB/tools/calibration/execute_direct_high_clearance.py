"""One-command MoveJ for preflighted, high-clearance calibration poses."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.execute_joint_path import (
    EXECUTE_TOKEN, JOINT_MIN, JOINT_MAX, _angles, _remote,
)
from tools.calibration.resume_capture_batch import open_port
from canmv.retreat_safety import _box_in_board, board_transform, segment_sampling_margin


ROOT = Path(__file__).resolve().parents[2]
OLD_BOARD = ROOT / 'calibration_data/results/board_in_base.json'
OLD_TOOL = ROOT / 'calibration_data/results/tool_tip_tcp_active.json'
RUN = ROOT / 'calibration_data/recalibration_20261005/resume_20261005'
NEW_BOARD = RUN / 'repeat_anchor/fresh_batch_plan.json'
from tools.active_calibration import BOARD_IN_BASE_PATH  # noqa: E402
ACTIVE_BOARD = BOARD_IN_BASE_PATH
TOOL_PROFILE = ROOT / 'calibration_data/gripper_tcp/first_grasp_conservative_profile.json'


def preflight(start, target, minimum_clearance_mm=100.0):
    start = np.asarray(start, dtype=float)
    target = np.asarray(target, dtype=float)
    if start.shape != (6,) or target.shape != (6,):
        raise ValueError('Six joint angles required')
    if not np.isfinite(start).all() or not np.isfinite(target).all():
        raise ValueError('Non-finite joint angle')
    if np.any(start < JOINT_MIN) or np.any(start > JOINT_MAX):
        raise ValueError('Start outside normal joint limits')
    if np.any(target < JOINT_MIN) or np.any(target > JOINT_MAX):
        raise ValueError('Target outside normal joint limits')
    if np.max(np.abs(target - start)) > 50:
        raise ValueError('Direct move exceeds 50 degrees on one axis')
    if not 60 <= minimum_clearance_mm <= 150:
        raise ValueError('Required geometric clearance must be 60--150 mm')
    old_board_data = json.loads(OLD_BOARD.read_text(encoding='utf-8'))
    old_tool_data = json.loads(OLD_TOOL.read_text(encoding='utf-8'))
    if old_board_data.get('status') != 'accepted' or old_tool_data.get('status') != 'accepted':
        raise ValueError('Historical geometric path references unavailable')
    old_board = np.asarray(old_board_data['T_base_board'])
    new_board = np.asarray(json.loads(NEW_BOARD.read_text(encoding='utf-8'))['T_base_board_temporary'])
    old_inverse, new_inverse = np.linalg.inv(old_board), np.linalg.inv(new_board)
    old_pointer = np.asarray(old_tool_data['tool_tip_offset_tool_mm'] + [1.0])
    minimum_old = float('inf')
    minimum_new = float('inf')
    for joints in np.linspace(start, target, 201):
        transform = np.asarray(forward_kinematics(joints)['T_base_tcp'])
        minimum_old = min(minimum_old, float(-(old_inverse @ transform @ old_pointer)[2]))
        minimum_new = min(minimum_new, float(-(new_inverse @ transform @ [0, 0, 140, 1])[2]))
    if minimum_old < minimum_clearance_mm or minimum_new < minimum_clearance_mm:
        raise ValueError('Direct path lacks required predicted pointer clearance')
    active_board_data = json.loads(ACTIVE_BOARD.read_text(encoding='utf-8'))
    if active_board_data.get('status') != 'accepted':
        raise ValueError('Active board transform unavailable')
    board = board_transform(active_board_data['T_base_board'])
    profile = json.loads(TOOL_PROFILE.read_text(encoding='utf-8'))
    if profile.get('evidence_level') != 'invalidated_after_second_table_contact':
        raise ValueError('Expected historical tool profile changed; recheck geometry')
    component_minima = {part['name']: float('inf') for part in profile['components']}
    for joints in np.linspace(start, target, 1001):
        pose = forward_kinematics(joints)
        for part in profile['components']:
            center, rotation, half = _box_in_board(part, pose, board)
            gap = -center[2] - sum(abs(rotation[2][j]) * half[j] for j in range(3))
            component_minima[part['name']] = min(component_minima[part['name']], gap)
    sampling = segment_sampling_margin(start.tolist(), target.tolist(), profile, 1000)
    if min(component_minima.values()) < minimum_clearance_mm + sampling:
        raise ValueError('Full-tool path lacks required predicted board clearance')
    return dict(start_joints_deg=start.tolist(), target_joints_deg=target.tolist(),
                minimum_old_board_clearance_mm=minimum_old,
                minimum_new_board_clearance_mm=minimum_new,
                component_minimum_board_clearance_mm=component_minima,
                sampling_margin_mm=sampling,
                minimum_required_clearance_mm=minimum_clearance_mm,
                prediction_note='Historical invalidated tool dimensions used only for high-clearance geometric sensitivity check; not a certified collision model')


def execute(target, speed, acceleration, token, minimum_clearance_mm=100.0):
    if token != EXECUTE_TOKEN:
        raise ValueError('Execution token required')
    if not (0 < speed <= 8) or not (1 <= acceleration <= 8):
        raise ValueError('Speed or acceleration outside calibration range')
    with open_port() as port:
        readings = np.asarray([_angles(port) for _ in range(3)])
        if np.max(np.ptp(readings, axis=0)) > .1:
            raise RuntimeError('Robot not stationary')
        record = preflight(readings[-1], target, minimum_clearance_mm)
        if _remote(port, "__import__('dummy_controller').get_controller().state", '__STATE__') != 'READY':
            raise RuntimeError('Controller not ready')
        grip = _remote(port, "__import__('local_gripper').status()", '__GRIP__')
        if "'last_cli_pulse_us': 2000" not in grip or "'pwm_active': True" not in grip:
            raise RuntimeError('Gripper must be open and active')
        armed = False
        try:
            if _remote(port, "__import__('dummy_controller').arm_motion('I_UNDERSTAND_MOTION',300)", '__ARM__') != 'True':
                raise RuntimeError('Motion authorization rejected')
            armed = True
            _remote(port, "__import__('dummy_controller').set_joint_speed(%.9g)" % speed, '__SPEED__')
            _remote(port, "__import__('dummy_controller').set_joint_acc(%.9g)" % acceleration, '__ACC__')
            _remote(port, "__import__('dummy_controller').robot_enable(True)", '__ENABLE__')
            values = ','.join('%.10g' % value for value in target)
            if _remote(port, "__import__('dummy_controller').move_j(%s)" % values, '__MOVE__') != 'True':
                raise RuntimeError('Single MoveJ rejected')
            print('MOVE_ACCEPTED', target, flush=True)
            maximum_delta = float(np.max(np.abs(np.asarray(target) - readings[-1])))
            deadline = time.monotonic() + max(20, 3 * maximum_delta / speed + 15)
            while time.monotonic() < deadline:
                feedback = _angles(port)
                error = float(np.max(np.abs(feedback - target)))
                print('FEEDBACK', np.round(feedback, 3).tolist(), 'error', round(error, 3), flush=True)
                if error <= .4:
                    time.sleep(.3)
                    final = _angles(port)
                    if np.max(np.abs(final - target)) <= .4:
                        record.update(achieved_joints_deg=final.tolist(),
                                      max_final_error_deg=float(np.max(np.abs(final - target))),
                                      speed_deg_s=speed, acceleration_percent=acceleration,
                                      motion_commands_sent=1)
                        return record
                time.sleep(.4)
            raise RuntimeError('Single MoveJ tracking timeout')
        finally:
            if armed:
                _remote(port, "__import__('dummy_controller').disarm()", '__DISARM__')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('joints', nargs=6, type=float)
    parser.add_argument('--speed', type=float, default=6)
    parser.add_argument('--acceleration', type=float, default=5)
    parser.add_argument('--minimum-clearance-mm', type=float, default=100)
    parser.add_argument('--execute', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = execute(np.asarray(args.joints), args.speed, args.acceleration,
                     args.execute, args.minimum_clearance_mm)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print('MOVE_DONE', result['achieved_joints_deg'], flush=True)


if __name__ == '__main__':
    main()
