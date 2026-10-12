"""Replay distinct real paper placements; diagnostic evidence, never motion approval."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from tools.grasp.pose6d_board_preview import build_board_preview, rigid, _span


def validate_positions(directories):
    report = {'mode': 'multi_position_paper_diagnostic', 'execution_allowed': False,
              'actuation_enabled': False, 'physical_positions_verified': False,
              'block_reasons': [], 'positions': [],
              'limitations': ['纸面接触来自现场摆位说明，图像不能独立测出真实接触高度',
                              '共用相机内参与打印尺度，纸面相对误差不等于基座或 TCP 绝对误差',
                              '目前未核验工具闭合轴、完整碰撞包络和运动路径']}
    paper_poses = []
    for directory in directories:
        directory = Path(directory).resolve()
        preview = build_board_preview(directory)
        if not preview['preview_valid']:
            report['block_reasons'].append('%s: %s' % (directory, '; '.join(preview['block_reasons'])))
            continue
        board_xy = np.asarray(preview['top_board_mm'][:2], float)
        frames = preview['frames']
        methods = preview['analysis']['bottom_center_by_board_method_mm']
        old = [row['old_chain_heights']['bottom_center_mm'] for row in frames]
        paper_poses.extend(rigid(row['board_methods']['apriltag']['T_camera_board'])
                           for row in preview['analysis']['frames'])
        report['positions'].append({
            'directory': str(directory), 'evidence_kind': preview['deployment_provenance'],
            'raw_image_sha256': [hashlib.sha256((directory / row['image']).read_bytes()).hexdigest()
                                 for row in frames],
            'board_xy_mm': board_xy.tolist(),
            'board_bottom_center_mm': methods,
            'old_chain_bottom_center_mm': {'min': min(old), 'max': max(old),
                                           'mean': float(np.mean(old))},
            'frame_count': len(frames),
            'paper_markers_per_frame': [row['coverage']['marker_count'] for row in frames],
            'maximum_spatial_holdout_rms_px': max(
                row['coverage']['spatial_holdout']['heldout_rms_max_px'] for row in frames),
            'maximum_plane_disagreement_mm': max(
                row['coverage']['spatial_holdout']['plane_disagreement_max_mm'] for row in frames)})
    if len(report['positions']) < 3:
        report['block_reasons'].append('需要至少三个合格的实物摆位')
        return report
    if sum(p['evidence_kind'] == 'verified_capture_manifest' for p in report['positions']) < 2:
        report['block_reasons'].append('至少两个摆位须有完整板端部署与原图来源清单')
        return report
    # Cluster repeated exposures/commands of the same physical placement.
    distinct = []
    for entry in report['positions']:
        if all(np.linalg.norm(np.asarray(entry['board_xy_mm']) -
                              np.asarray(other['board_xy_mm'])) >= 10 for other in distinct):
            distinct.append(entry)
    report['distinct_positions'] = [entry['board_xy_mm'] for entry in distinct]
    if len(distinct) < 3:
        report['block_reasons'].append('物块未形成三个相隔至少 10 mm 的独立纸面位置')
        return report
    points = np.asarray([entry['board_xy_mm'] for entry in distinct])
    areas = [abs(np.linalg.det(np.stack((points[j] - points[i], points[k] - points[i])))) / 2
             for i in range(len(points)) for j in range(i+1, len(points))
             for k in range(j+1, len(points))]
    report['largest_triangle_area_mm2'] = float(max(areas))
    if max(areas) < 100:
        report['block_reasons'].append('三个位置几乎共线，尚不能检查平面空间变化')
        return report
    stability = _span(paper_poses)
    report['paper_camera_between_positions'] = stability
    if stability['position_span_mm'] > 2 or stability['rotation_span_deg'] > .5:
        report['block_reasons'].append('不同摆位间纸面与相机的相对姿态变化过大')
        return report
    bottoms = [entry['board_bottom_center_mm']['apriltag']['mean'] for entry in distinct]
    report['paper_relative_bottom_center_mm'] = {
        'min': float(min(bottoms)), 'max': float(max(bottoms)),
        'mean': float(np.mean(bottoms)), 'span': float(max(bottoms) - min(bottoms))}
    if report['paper_relative_bottom_center_mm']['span'] > 2:
        report['block_reasons'].append('不同摆位间纸面相对底面高度变化超过 2 mm')
        return report
    report['verified_scope'] = '三处不同纸面摆位的相对几何重复性；不包含基座绝对精度或抓取放行'
    report['physical_positions_verified'] = True
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = validate_positions(args.directories)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('physical_positions_verified=', result['physical_positions_verified'])
    for reason in result['block_reasons']:
        print('BLOCK:', reason)
    print('saved=', args.output)
    return 0 if result['physical_positions_verified'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
