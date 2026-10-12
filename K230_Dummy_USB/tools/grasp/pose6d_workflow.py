"""One-command, read-only live 6D paper-reference capture and preview.

Uses the already-running Vision camera. No motion, gripper, authorization,
homing, or calibration write is part of this workflow.
"""
from __future__ import annotations

import argparse
import ast
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import uuid

from tools.grasp.diagnose_pose6d_height import capture, ROOT


def local_status():
    """Describe actual configuration evidence without opening hardware."""
    reasons = ['6D 候选闭合方向尚未标定到实际夹爪工具系',
               '纸面到基座的绝对精度与完整 6D 路径尚未验收']
    for relative, field, valid, reason in (
        ('results/gripper_tcp_active.json', 'status', 'active', '夹爪 TCP 尚未重新验收'),
        ('gripper_tcp/first_grasp_conservative_profile.json', 'measured', True,
         '夹爪主体、相机和支架包络尚未完成实测')):
        try:
            data = json.loads((ROOT/'calibration_data'/relative).read_text(encoding='utf-8'))
            if data.get(field) != valid:
                reasons.append(reason)
            if data.get('safety', {}).get('automatic_motion_forbidden') is True:
                reasons.append('活动 TCP 配置仍禁止自动运动')
        except (OSError, ValueError) as error:
            reasons.append('验收配置读取失败：'+str(error))
    return {'mode': 'configuration_only', 'execution_allowed': False,
            'block_reasons': reasons,
            'commands': ['grasp6d preview', 'grasp6d status']}


def _health(port):
    from tools.upload_canmv_files import command
    source = ("import sys,cube_pose_runtime,dummy_controller as dc; "
              "_p6st=sys.modules['vision_service'].get_service().status(log=False); "
              "print('POSE6D_HEALTH=',{'vision':_p6st['state'],"
              "'cube_state':(_p6st.get('cube_pose') or {}).get('state'),"
              "'fps':_p6st.get('fps'),'error':_p6st.get('last_error'),"
              "'pose_error':_p6st.get('cube_pose_error'),'dummy':dc.get_controller().state,"
              "'authorization':dc.get_controller().authorization_status(log=False),"
              "'process_restored':cube_pose_runtime.CubePoseRuntime.process.__name__=='process',"
              "'temporary_globals':[k for k in globals() if k.startswith('_hr_')]}); del _p6st")
    reply = command(port, source).decode('utf-8', 'replace')
    match = re.search(r'^POSE6D_HEALTH=\s*(.+)\r?$', reply, re.M)
    if match is None:
        raise RuntimeError('采图后的设备状态未返回')
    return ast.literal_eval(match[1].strip())


def run_preview(port_name='COM11', *, port=None, directory=None, emit=print):
    """Preserve a supplied CLI connection and always write the outcome."""
    import serial
    from contextlib import nullcontext
    from tools.grasp.pose6d_board_preview import build_board_preview

    if directory is None:
        name = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:8]
        directory = ROOT/'calibration_data/grasp_runs/pose6d'/name
    directory = Path(directory).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    report_path = directory/'board_preview.json'
    if report_path.exists() or any(directory.glob('heightrepeat_*')):
        raise ValueError('输出目录已有证据，请使用新目录')
    report = {'preview_valid': False, 'execution_allowed': False,
              'actuation_enabled': False, 'block_reasons': []}
    owns_port = port is None
    if owns_port:
        port = serial.Serial(port=None, baudrate=115200, timeout=.1, write_timeout=2)
        port.dtr = False
        port.rts = False
        port.port = port_name
    try:
        with port if owns_port else nullcontext(port):
            try:
                emit('6D 预览：采集 3 帧原图，保持黄块与机械臂静止；保存时 LCD 会短暂停顿')
                capture(port_name, directory, port=port, emit=emit)
                emit('原图下载完成，正在核验纸面与方块几何')
                report = build_board_preview(directory)
                if not report.get('eligible_for_live_preview'):
                    report['preview_valid'] = False
                    report.setdefault('block_reasons', []).append('板端部署与原图来源未完成核验')
            finally:
                # Health read is independent of preview validity; retain the
                # original failure when the serial link has also gone away.
                try:
                    report['health_after'] = _health(port)
                    if (not report['health_after']['process_restored'] or
                            report['health_after']['temporary_globals'] or
                            report['health_after']['vision'] != 'RUNNING' or
                            report['health_after']['cube_state'] != 'FOUND' or
                            report['health_after']['dummy'] != 'READY' or
                            report['health_after']['error'] or report['health_after']['pose_error']):
                        report['preview_valid'] = False
                        report.setdefault('block_reasons', []).append('采图后的视觉状态或临时方法清理未通过')
                except Exception as error:
                    report['preview_valid'] = False
                    report.setdefault('block_reasons', []).append('收尾状态无法确认：'+str(error))
    except KeyboardInterrupt:
        report['preview_valid'] = False
        report.setdefault('block_reasons', []).append('用户中断采集')
    except Exception as error:
        report['preview_valid'] = False
        report.setdefault('block_reasons', []).append(str(error))
    finally:
        # This is an observation pipeline even if an imported implementation
        # accidentally adds a field indicating readiness.
        report['execution_allowed'] = False
        report['actuation_enabled'] = False
        report['source'] = 'live_capture'
        report['report_path'] = str(report_path)
        report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    if report['preview_valid']:
        geometry = report['geometry']
        emit('6D 纸面预览：顶面 %.2f mm，底面中心 %.2f mm，倾角 %.2f°' % (
            geometry['top_height_mm'],geometry['bottom_center_height_mm'],geometry['tilt_deg']))
        emit('预览通过，动作未开放；'+ '；'.join(report.get('execution_block_reasons', [])))
    else:
        emit('6D 预览未通过：'+'；'.join(report.get('block_reasons', [])))
    emit('证据：'+str(report_path))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='COM11')
    parser.add_argument('--directory', type=Path)
    parser.add_argument('--status', action='store_true')
    args = parser.parse_args()
    if args.status:
        for reason in local_status()['block_reasons']:
            print(reason)
        return 0
    report = run_preview(args.port, directory=args.directory)
    return 0 if report['preview_valid'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
