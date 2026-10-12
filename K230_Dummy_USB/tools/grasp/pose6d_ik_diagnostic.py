"""Check 6D preview points against legacy fixed-wrist XYZ IK, without motion.

This is a reachability diagnostic, not a 6D orientation or collision planner.
The active 125 mm TCP is invalidated after table contact and is used here only
as an explicitly labelled hypothetical geometry assumption.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from tools.grasp.grasp_planner import (JOINT_MAX, JOINT_MIN,
                                       REFERENCE_GRASP_JOINTS_DEG,
                                       solve_position_ik)
from tools.grasp.tool_tcp import DEFAULT_CONFIG, load_active_gripper_tcp


def diagnose(preview_path):
    path = Path(preview_path).resolve()
    source = path.read_bytes()
    preview = json.loads(source)
    report = {'schema_version': 1, 'mode': 'pose6d_xyz_ik_diagnostic_only',
              'source_report': str(path), 'source_sha256': hashlib.sha256(source).hexdigest(),
              'execution_allowed': False, 'actuation_enabled': False,
              'orientation_accepted': False, 'collision_accepted': False,
              'points': {}, 'block_reasons': []}
    if (preview.get('preview_valid') is not True or
            preview.get('execution_allowed') is not False or
            preview.get('actuation_enabled') is not False or
            preview.get('geometry') is None):
        report['block_reasons'].append('输入不是合格且只读的 6D 预览')
        return report
    tcp = load_active_gripper_tcp(DEFAULT_CONFIG, allow_blocked=True)
    offset = tcp['gripper_tcp_offset_tool_mm']
    report['tcp_assumption_mm'] = offset
    report['tcp_status'] = tcp['status']
    if tcp['status'] != 'active' or tcp.get('safety', {}).get('automatic_motion_forbidden') is not False:
        report['block_reasons'].append('使用的是失效 TCP 的假设长度，不能形成运动目标')
    q = np.asarray(preview['analysis']['joints_deg'], float)
    if q.shape != (6,) or not np.isfinite(q).all():
        report['block_reasons'].append('当前关节反馈无效')
        return report
    report['current_joint_out_of_range'] = [int(i + 1) for i in range(6)
                                            if q[i] < JOINT_MIN[i] or q[i] > JOINT_MAX[i]]
    if report['current_joint_out_of_range']:
        report['block_reasons'].append('当前关节反馈超出软件限位')
    for name, key in (('grasp_center', 'proposed_grasp_center_base_mm'),
                      ('pregrasp', 'pregrasp_base_mm')):
        try:
            answer = solve_position_ik(preview['geometry'][key],
                                       REFERENCE_GRASP_JOINTS_DEG, offset)
            report['points'][name] = {
                'xyz_position_ik_found': True,
                'position_error_mm': answer['position_error_mm'],
                'reference_seed_travel_norm_deg': answer['joint_travel_norm_deg']}
        except (ValueError, RuntimeError) as error:
            report['points'][name] = {'xyz_position_ik_found': False, 'reason': str(error)}
    report['fixed_wrist_assumption_deg'] = REFERENCE_GRASP_JOINTS_DEG[3:].tolist()
    report['block_reasons'].extend([
        '仅测试既有固定腕姿的 XYZ 可达性，未实现 6D 闭合轴映射',
        '未检查当前姿态到预抓取、下降及抬升的完整碰撞路径',
        '纸面到基座的绝对精度未完成独立实物验收'])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('preview', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = diagnose(args.preview)
    output = args.output or args.preview.with_name('ik_diagnostic.json')
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('XYZ IK:', {name: point['xyz_position_ik_found']
                      for name, point in result['points'].items()})
    print('execution_allowed=False；saved=', output)
    return 0 if result['points'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
