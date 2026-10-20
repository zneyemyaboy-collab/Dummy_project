"""One direct MoveJ to a predeclared, table-clear fingertip measurement pose.

The historical collision profile is invalid.  Poses are restricted to a
previously executed hover-to-grasp path for supervised physical measurement;
this does not certify arbitrary grasp motion.
"""
from __future__ import annotations

import argparse
import ast
import itertools
import json
import time
from pathlib import Path

import numpy as np

from canmv.retreat_safety import _box_in_board, board_transform, segment_sampling_margin
from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.execute_joint_path import (
    EXECUTE_TOKEN, JOINT_MAX, JOINT_MIN, _angles, _remote,
)
from tools.calibration.resume_capture_batch import open_port


ROOT = Path(__file__).resolve().parents[2]
PLAN_PATH = ROOT / 'calibration_data/recalibration_20261005/resume_20261005/second_grasp/second_grasp_plan.json'
from tools.active_calibration import BOARD_IN_BASE_PATH  # noqa: E402
BOARD_PATH = BOARD_IN_BASE_PATH
PROFILE_PATH = ROOT / 'calibration_data/gripper_tcp/first_grasp_conservative_profile.json'
MEASUREMENT_PATH = ROOT / 'calibration_data/gripper_tcp/finger_tip_measurement_20261006.json'
STAGES = {
    'mid': (0.0, 0.5, 40.0),
    'near': (0.5, 0.8, 24.0),
    'low': (0.8, 1.0, 11.5),
    'retract': (1.0, 0.0, 11.5),
}
EMPIRICAL_RESERVE_MM = 15.0


def preflight(start, stage='mid'):
    start_alpha, target_alpha, minimum_model_gap_mm = STAGES[stage]
    record = json.loads(PLAN_PATH.read_text(encoding='utf-8'))
    hover = np.asarray(record['hover_joints_deg'], dtype=float)
    grasp = np.asarray(record['grasp_joints_deg'], dtype=float)
    expected_start = hover + start_alpha * (grasp - hover)
    target = hover + target_alpha * (grasp - hover)
    if np.max(np.abs(start - expected_start)) > 0.3:
        raise ValueError('Robot is not at the recorded probe start')
    if np.any(start < JOINT_MIN) or np.any(start > JOINT_MAX):
        raise ValueError('Start outside joint limits')
    if np.any(target < JOINT_MIN) or np.any(target > JOINT_MAX):
        raise ValueError('Target outside joint limits')
    max_delta = 20 if stage == 'retract' else 15
    if np.max(np.abs(target - start)) > max_delta:
        raise ValueError('Probe joint delta exceeds allowed range')
    board_data = json.loads(BOARD_PATH.read_text(encoding='utf-8'))
    if board_data.get('status') != 'accepted' or board_data.get('quality', {}).get('accepted') is not True:
        raise ValueError('Board transform not accepted')
    board = board_transform(board_data['T_base_board'])
    profile = json.loads(PROFILE_PATH.read_text(encoding='utf-8'))
    if profile.get('evidence_level') != 'invalidated_after_second_table_contact':
        raise ValueError('Expected historical tool profile changed; recheck geometry')
    minima = {part['name']: float('inf') for part in profile['components']}
    for joints in np.linspace(start, target, 1001):
        pose = forward_kinematics(joints)
        for part in profile['components']:
            center, rotation, half = _box_in_board(part, pose, board)
            gap = -center[2] - sum(abs(rotation[2][j]) * half[j] for j in range(3))
            minima[part['name']] = min(minima[part['name']], gap)
    sampling = segment_sampling_margin(start.tolist(), target.tolist(), profile, 1000)
    if min(minima.values()) < minimum_model_gap_mm + sampling:
        raise ValueError('Probe path lacks required full-tool model clearance')
    result = {
        'purpose': 'supervised physical fingertip measurement on a cleared board',
        'start_joints_deg': start.tolist(),
        'target_joints_deg': target.tolist(),
        'joint_path_alpha_start': start_alpha,
        'joint_path_alpha_target': target_alpha,
        'component_minimum_board_clearance_mm': minima,
        'sampling_margin_mm': sampling,
        'minimum_model_gap_mm': minimum_model_gap_mm,
        'empirical_error_reserve_mm': EMPIRICAL_RESERVE_MM,
        'minimum_gap_after_empirical_reserve_mm': min(minima.values()) - EMPIRICAL_RESERVE_MM - sampling,
        'profile_status': profile['evidence_level'],
        'profile_cannot_be_activated_from_this_probe': True,
    }
    if stage == 'low':
        measured = json.loads(MEASUREMENT_PATH.read_text(encoding='utf-8'))
        near = measured['near_descent_probe']
        gap = near['actual_fingertip_to_board_plane_gap_mm']
        if near.get('any_board_contact_user_report') is not False:
            raise ValueError('Previous near probe has no confirmed contact-free observation')
        observed_min = min(float(gap['left']), float(gap['right']))
        if observed_min < 28:
            raise ValueError('Measured near-probe fingertip clearance below 28 mm')
        # For any rigid fingertip point in this deliberately oversized volume,
        # bound its vertical drop along the last part of the observed path.
        # The box is a geometric assumption for this probe, not an accepted
        # physical tool envelope or a substitute for measuring the mount.
        corners = np.asarray([
            [x, y, z, 1.0]
            for x, y, z in itertools.product((-100., 100.), (-100., 100.), (60., 200.))
        ]).T
        inverse_board = np.linalg.inv(np.asarray(board_data['T_base_board'], dtype=float))
        base_heights = (inverse_board @ np.asarray(forward_kinematics(start)['T_base_tcp']) @ corners)[2]
        maximum_drop = 0.0
        for joints in np.linspace(start, target, 1001):
            heights = (inverse_board @ np.asarray(forward_kinematics(joints)['T_base_tcp']) @ corners)[2]
            maximum_drop = max(maximum_drop, float(np.max(heights - base_heights)))
        lower_bound = observed_min - maximum_drop - 1.0 - 3.3
        if lower_bound < 5.0:
            raise ValueError('Physical-gap propagation lacks 5 mm board clearance')
        result['observed_start_fingertip_gap_mm'] = observed_min
        result['oversized_tip_coordinate_box_tcp_mm'] = [[-100, 100], [-100, 100], [60, 200]]
        result['maximum_fingertip_vertical_drop_mm'] = maximum_drop
        result['extra_sampling_and_board_allowance_mm'] = 4.3
        result['propagated_minimum_gap_mm'] = lower_bound
        result['propagated_bound_is_conditioned_on_tip_box_assumption'] = True
    if stage == 'retract':
        measured = json.loads(MEASUREMENT_PATH.read_text(encoding='utf-8'))
        low = measured['low_descent_probe']
        gap = low['actual_fingertip_to_board_plane_gap_mm']
        if (low.get('any_board_contact_user_report') is not False or
                min(float(gap['left']), float(gap['right'])) < 15):
            raise ValueError('Low-pose clearance is not physically confirmed')
        # Every sampled component's clearance must stay at or above its start
        # clearance while returning on the same joint-space line.
        start_pose = forward_kinematics(start)
        for part in profile['components']:
            center, rotation, half = _box_in_board(part, start_pose, board)
            initial_gap = -center[2] - sum(abs(rotation[2][j]) * half[j] for j in range(3))
            if minima[part['name']] < initial_gap - 0.2:
                raise ValueError('Retract path descends before rising: ' + part['name'])
        result['observed_start_fingertip_gap_mm'] = min(float(gap['left']), float(gap['right']))
        result['all_model_component_gaps_non_decreasing'] = True
    return result


def execute(token, stage):
    if token != EXECUTE_TOKEN:
        raise ValueError('Execution token required')
    with open_port() as port:
        readings = np.asarray([_angles(port) for _ in range(3)])
        if np.max(np.ptp(readings, axis=0)) > .1:
            raise RuntimeError('Robot is not stationary')
        result = preflight(readings[-1], stage)
        if _remote(port, "__import__('dummy_controller').get_controller().state", '__STATE__') != 'READY':
            raise RuntimeError('Controller not ready')
        grip = ast.literal_eval(_remote(port, "__import__('local_gripper').status()", '__GRIP__'))
        if grip.get('last_cli_pulse_us') != 2000 or grip.get('pwm_active') is not True:
            raise RuntimeError('Gripper must be open and active')
        auth = ast.literal_eval(_remote(port, "__import__('dummy_controller').authorization_status()", '__AUTH__'))
        if auth.get('motion_armed') or auth.get('maintenance_armed'):
            raise RuntimeError('Unexpected existing motion authorization')
        armed = False
        try:
            if _remote(port, "__import__('dummy_controller').arm_motion('I_UNDERSTAND_MOTION',300)", '__ARM__') != 'True':
                raise RuntimeError('Motion authorization rejected')
            armed = True
            speed = 2 if stage == 'low' else 3
            _remote(port, "__import__('dummy_controller').set_joint_speed(%d)" % speed, '__SPEED__')
            _remote(port, "__import__('dummy_controller').set_joint_acc(3)", '__ACC__')
            _remote(port, "__import__('dummy_controller').robot_enable(True)", '__ENABLE__')
            values = ','.join('%.10g' % value for value in result['target_joints_deg'])
            if _remote(port, "__import__('dummy_controller').move_j(%s)" % values, '__MOVE__') != 'True':
                raise RuntimeError('Single MoveJ rejected')
            result['motion_commands_sent'] = 1
            deadline = time.monotonic() + 25
            target = np.asarray(result['target_joints_deg'])
            while time.monotonic() < deadline:
                feedback = _angles(port)
                error = float(np.max(np.abs(feedback - target)))
                print('FEEDBACK', np.round(feedback, 3).tolist(), 'error', round(error, 3), flush=True)
                if error <= .4:
                    time.sleep(.3)
                    final = _angles(port)
                    if np.max(np.abs(final - target)) <= .4:
                        result['achieved_joints_deg'] = final.tolist()
                        result['max_final_error_deg'] = float(np.max(np.abs(final - target)))
                        return result
                time.sleep(.4)
            raise RuntimeError('Single MoveJ tracking timeout')
        finally:
            if armed:
                _remote(port, "__import__('dummy_controller').disarm()", '__DISARM__')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stage', choices=sorted(STAGES), default='mid')
    parser.add_argument('--execute', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = execute(args.execute, args.stage)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2), encoding='utf-8')
    print('MOVE_DONE', result['achieved_joints_deg'], flush=True)


if __name__ == '__main__':
    main()
