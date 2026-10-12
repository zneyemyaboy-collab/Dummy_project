"""Execute a predeclared high-clearance capture plan, with encoder-bound frames."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import serial

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.upload_canmv_files import enter_friendly_repl
from tools.calibration.execute_joint_path import (
    _angles, execute, EXECUTE_TOKEN, JOINT_MIN, JOINT_MAX, plan_path,
)
from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.capture_client import (
    check_capture_safety, start_capture, stop_capture,
    request_capture, download_capture, analyze_image,
)


def open_port():
    port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
    port.dtr = False
    port.rts = False
    port.port = 'COM11'
    port.open()
    enter_friendly_repl(port)
    return port


def validate_leg(start, target, board_matrix):
    start, target = np.asarray(start), np.asarray(target)
    if np.any(start < JOINT_MIN) or np.any(start > JOINT_MAX):
        raise ValueError('Starting joints outside normal limits')
    count = max(2, math.ceil(float(np.max(np.abs(target - start))) / 3))
    plan = plan_path(start, target, count,
                     ROOT / 'calibration_data/results/board_in_base.json',
                     ROOT / 'calibration_data/results/tool_tip_tcp_active.json')
    inverse = np.linalg.inv(board_matrix)
    clearances = []
    for q in np.linspace(start, target, 101):
        T = np.asarray(forward_kinematics(q)['T_base_tcp'])
        clearances.append(float(-(inverse @ T @ [0, 0, 140, 1])[2]))
    if min(clearances) < 50:
        raise ValueError('Temporary board model predicts insufficient clearance')
    return count, plan, min(clearances)


def run(folder, first, last, token, stationary=False):
    if token != EXECUTE_TOKEN:
        raise ValueError('Explicit execution token required')
    plan = json.loads((folder / 'fresh_batch_plan.json').read_text(encoding='utf-8'))
    output = folder / 'fresh_batch'
    output.mkdir(exist_ok=True)
    for index in range(first - 1, last):
        row = plan['samples'][index]
        record_path = output / ('sample_%02d.json' % (index + 1))
        if record_path.exists():
            raise RuntimeError('Refusing to overwrite an existing sample')
        with open_port() as port:
            readings = np.asarray([_angles(port) for _ in range(3)])
            if np.max(np.ptp(readings, axis=0)) > .1:
                raise RuntimeError('Robot not stationary at start')
            start = readings[-1]
        count, planned, clearance = validate_leg(
            start, row['joints_deg'], np.asarray(plan['T_base_board_temporary']))
        print('POSE_BEGIN', index + 1, row['role'], row['joints_deg'], flush=True)
        if stationary:
            if np.max(np.abs(start - row['joints_deg'])) > .3:
                raise RuntimeError('Stationary capture is not at target joints')
            motion = dict(mode='stationary_no_motion', achieved_joints_deg=start.tolist())
        else:
            motion = execute('COM11', row['joints_deg'], count, 3, 4, token,
                             ROOT / 'calibration_data/results/board_in_base.json',
                             ROOT / 'calibration_data/results/tool_tip_tcp_active.json')
        time.sleep(.5)
        with open_port() as port:
            check_capture_safety(port)
            try:
                start_capture(port, 10)
                # Verify settling after camera startup, before the exposure.
                deadline = time.monotonic() + 12
                while True:
                    stable = np.asarray([_angles(port) for _ in range(3)])
                    if (np.max(np.ptp(stable, axis=0)) <= .1 and
                            np.max(np.abs(stable[-1] - row['joints_deg'])) <= .3):
                        break
                    if time.monotonic() >= deadline:
                        raise RuntimeError('Joints did not settle before exposure')
                    time.sleep(.3)
                before = _angles(port)
                remote = request_capture(port, 'batchR5', 95)
                after = _angles(port)
                image, metadata = download_capture(port, remote, output, chunk_bytes=4096)
            finally:
                stop_capture(port)
        drift = float(np.max(np.abs(before - after)))
        # The camera is attached before J6; J6 rotates only the gripper.
        # Keep all six measurements, but assess camera stability on J1--J5.
        camera_drift = float(np.max(np.abs(before[:5] - after[:5])))
        quality = analyze_image(image)
        data = json.loads(metadata.read_text(encoding='utf-8'))
        data.update(camera_mount='eye_in_hand', camera_mount_frame='wrist_before_j6',
                    board_fixed_in_base=True, joints_deg=((before + after) / 2).tolist(),
                    joints_before=before.tolist(), joints_after=after.tolist(),
                    role=row['role'], planned_index=index + 1,
                    synchronization='actual encoder readings bracketing exposure, before download',
                    joint_drift_deg=drift, camera_mount_joint_drift_deg=camera_drift)
        metadata.write_text(json.dumps(data, indent=2), encoding='utf-8')
        accepted = (camera_drift <= .15 and drift <= .5 and quality['tag_count'] >= 6 and
                    quality['blur_score'] >= 20 and quality['coverage'] >= .08)
        record = dict(index=index + 1, role=row['role'], image=str(image.resolve()),
                      metadata=str(metadata.resolve()), motion=motion, quality=quality,
                      temporary_fingertip_clearance_mm=clearance,
                      joint_drift_deg=drift, camera_mount_joint_drift_deg=camera_drift,
                      capture_accepted=accepted)
        record_path.write_text(json.dumps(record, indent=2), encoding='utf-8')
        print('POSE_DONE', index + 1, 'tags', quality['tag_count'], 'blur',
              round(quality['blur_score'], 1), 'drift', drift, 'accepted', accepted,
              flush=True)
        if camera_drift > .15 or drift > .5 or quality['tag_count'] < 4:
            raise RuntimeError('Capture continuity or board visibility failed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--folder', type=Path, required=True)
    parser.add_argument('--first', type=int, required=True)
    parser.add_argument('--last', type=int, required=True)
    parser.add_argument('--execute', required=True)
    parser.add_argument('--stationary', action='store_true',
                        help='Capture only after the robot is already at the target; send no motion command')
    args = parser.parse_args()
    run(args.folder, args.first, args.last, args.execute, stationary=args.stationary)
