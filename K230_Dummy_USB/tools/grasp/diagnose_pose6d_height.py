"""Read-only same-frame board/cube height diagnostic; never changes calibration.

Run from K230_Dummy_USB. Requires running Vision and a stationary arm/scene.
--capture-port COM11 captures three raw grayscale frames (LCD can briefly stall).
Without that option, replays files in --directory. No motion commands are sent.
"""
from __future__ import annotations

import argparse
import ast
import hashlib
import json
import re
import sys
import time
from contextlib import nullcontext
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from tools.calibration.estimate_board_pose import solve_board_pose
from tools.grasp.cube_localization import MODEL_PATH, _camera_transform
from tools.grasp.pose6d_preview import rigid

ROOT = Path(__file__).resolve().parents[2]
INTRINSICS = ROOT / 'calibration_data/results/camera_intrinsics.json'
BOARD = ROOT / 'calibration_data/board/apriltag_36h11_5x6_a4.json'


def heights(t_board_cube, size=25.0):
    """Board +Z points below the paper; distinguish face center and lowest corner."""
    t = rigid(t_board_cube)
    center = t[:3, 3]
    normal = t[:3, 2]
    half = size / 2
    return {'top_center_mm': float(-(center+normal*half)[2]),
            'bottom_center_mm': float(-(center-normal*half)[2]),
            'lowest_corner_mm': float(-center[2]-half*np.abs(t[2, :3]).sum()),
            'tilt_deg': float(np.degrees(np.arccos(np.clip(-normal[2], -1, 1))))}


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def analyze(directory, min_board_markers=8):
    directory = Path(directory)
    if min_board_markers < 4:
        raise ValueError('At least four board markers are required')
    # Board firmware modules use top-level imports. This is PC math only.
    sys.path.insert(0, str(ROOT / 'canmv'))
    from marker_pose import (refine_corners_by_edges, estimate_marker_pose,
                             build_T_marker_cube, marker_pose_to_cube_pose, marker_points)
    from canmv import cube_pose_config as cfg
    if cfg.MARKER_FACE != '+Z':
        raise ValueError('Diagnostic requires the confirmed +Z marked face')
    model = read_json(MODEL_PATH)
    intrinsics = read_json(INTRINSICS)
    if (not np.allclose(model['camera_matrix'], intrinsics['camera_matrix']) or
            not np.allclose(model['dist_coeffs'], intrinsics['dist_coeffs'])):
        raise ValueError('Board and cube camera intrinsics do not match')
    report = {'mode': 'diagnostic_only', 'execution_allowed': False,
              'calibration_changed': False,
              'operator_ground_truth': {'support_height_mm': 0, 'paper_thickness_negligible': True,
                                       'paper_camera_and_homing_unchanged': True},
              'limitations': ['同帧比较共享内参，不能排除共同内参偏差',
                              '有限视场纸面标记用于诊断，不满足完整标定验收',
                              '静止重复帧不代表多个独立摆位的精度验收'],
              'calibration_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in (MODEL_PATH, INTRINSICS, BOARD)}, 'frames': []}
    qmeta = read_json(directory / 'joints.json')
    q0, q1 = np.asarray(qmeta['before']), np.asarray(qmeta['after'])
    if q0.shape != (6,) or q1.shape != (6,) or not np.isfinite([q0,q1]).all():
        raise ValueError('Invalid joint feedback')
    report['joint_span_deg'] = float(np.max(np.abs(q1-q0)))
    if report['joint_span_deg'] > .15:
        raise ValueError('Joint feedback changed during capture')
    report['joints_deg'] = q1.tolist()
    camera = _camera_transform((q0+q1)/2, model)
    old_board_camera = np.linalg.inv(np.asarray(model['T_base_board'])) @ camera
    offset = build_T_marker_cube(cfg.CUBE_SIZE_MM, cfg.MARKER_FACE,
                                 cfg.MARKER_INPLANE_ROT_DEG, cfg.MARKER_OFFSET_MM)
    for image_path in sorted(directory.glob('heightrepeat_*.pgm')):
        meta = read_json(image_path.with_suffix('.json'))
        im = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
        if im is None or im.shape != (240,400) or im.std() < 5:
            raise ValueError('Empty/invalid diagnostic frame: '+str(image_path))
        if meta['pose']['state'] != 'FOUND' or meta['pose']['valid'] is not True:
            raise ValueError('No valid same-frame cube pose: '+image_path.name)
        original = rigid(meta['raw_cube'])
        corners = refine_corners_by_edges(meta['corners'], lambda x,y:int(im[y,x]))
        if corners is None:
            raise ValueError('Fresh corner refinement failed')
        solved = estimate_marker_pose(corners,cfg.MARKER_SIZE_MM)
        if solved['ambiguity_ratio'] < cfg.AMBIGUITY_RATIO_MIN or solved['reproj_err_px'] >= cfg.MAX_REPROJ_ERR_PX:
            raise ValueError('Fresh cube pose failed quality gates')
        fresh = rigid(marker_pose_to_cube_pose(solved['T_camera_marker'],offset))
        ok,rv,tv=cv2.solvePnP(np.array(marker_points(cfg.MARKER_SIZE_MM),float),
                            np.array(corners,float),np.array(model['camera_matrix']),np.array(model['dist_coeffs']))
        if not ok:
            raise ValueError('Independent OpenCV PnP failed')
        independent=np.eye(4);independent[:3,:3]=cv2.Rodrigues(rv)[0];independent[:3,3]=tv.ravel()
        independent=independent @ offset
        row={'image':image_path.name,'image_sha256':hashlib.sha256(image_path.read_bytes()).hexdigest(),
             'frame_id':meta['frame_id'], 'ticks_ms':meta['ticks_ms'],
             'original_chain':heights(old_board_camera@original,cfg.CUBE_SIZE_MM),
             'fresh_chain':heights(old_board_camera@fresh,cfg.CUBE_SIZE_MM),
             'fresh_cube':{'corners':corners,'T_camera_cube':fresh.tolist(),
                           'reproj_err_px':solved['reproj_err_px'],'ambiguity_ratio':solved['ambiguity_ratio']},
             'same_corners_opencv_translation_delta_mm':float(np.linalg.norm(independent[:3,3]-fresh[:3,3])),
             'board_methods':{}}
        for method in ('none','subpix','apriltag'):
            board = solve_board_pose([image_path],INTRINSICS,BOARD,
                                     min_markers=min_board_markers,corner_refinement=method)
            if not board['quality']['accepted']:
                raise ValueError('Board diagnostic fit failed: '+method)
            relative=np.linalg.inv(np.array(board['T_camera_board']))@fresh
            row['board_methods'][method]={'heights':heights(relative,cfg.CUBE_SIZE_MM),
                'quality':board['quality'],'T_camera_board':board['T_camera_board'],'T_board_cube':relative.tolist()}
        report['frames'].append(row)
    if not report['frames']:
        raise ValueError('No heightrepeat PGM captures')
    for key, getter in [('old_chain_bottom_center_mm',lambda x:x['fresh_chain']['bottom_center_mm']),
                        ('same_frame_bottom_center_mm',lambda x:x['board_methods']['apriltag']['heights']['bottom_center_mm']),
                        ('same_frame_lowest_corner_mm',lambda x:x['board_methods']['apriltag']['heights']['lowest_corner_mm'])]:
        values=[getter(x) for x in report['frames']]
        report[key]={'min':min(values),'max':max(values),'mean':float(np.mean(values))}
    # Keep all corner methods visible; a smaller pixel residual does not by
    # itself prove a more accurate physical height.
    report['bottom_center_by_board_method_mm'] = {}
    for method in ('none', 'subpix', 'apriltag'):
        values = [row['board_methods'][method]['heights']['bottom_center_mm']
                  for row in report['frames']]
        report['bottom_center_by_board_method_mm'][method] = {
            'min': min(values), 'max': max(values), 'mean': float(np.mean(values))}
    return report


def capture(port_name, directory, *, port=None, emit=print, frame_count=3):
    """Capture with our own connection or the CLI's exclusively borrowed port."""
    import serial
    from tools.upload_canmv_files import command
    from tools.calibration.capture_client import download_file

    if type(frame_count) is not int or not 1 <= frame_count <= 3:
        raise ValueError('frame_count must be 1..3')
    def remote(source):
        reply=command(port,source,timeout=20).decode('utf-8','replace')
        match=re.search(r'^HEIGHT_CHECK=\s*(.+)\r?$',reply,re.M)
        if not match: raise RuntimeError('Missing board response: '+reply[-1000:])
        return ast.literal_eval(match[1].strip())
    directory = Path(directory)
    if any(directory.glob('heightrepeat_*')):
        raise ValueError('Capture needs a fresh directory; existing evidence is preserved')
    prefix='heightrepeat_'+datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
    source='''import cube_pose_runtime as _hr_module
import ujson as _hr_json
_hr_original=_hr_module.CubePoseRuntime.process
_hr_count=0
_hr_error=None
def _hr_process(self,frame,frame_id,stamp):
 global _hr_count,_hr_error
 result=_hr_original(self,frame,frame_id,stamp)
 try:
  data=bytearray(96000)
  for y in range(240):
   for x in range(400):
    p=frame.get_pixel(x,y)
    data[y*400+x]=p if isinstance(p,int) else ((p[0]*77+p[1]*150+p[2]*29)>>8)
  path='/sdcard/calibration_frames/PREFIX_%04d'%(_hr_count+1)
  with open(path+'.pgm','wb') as f:
   f.write(b'P5\\n400 240\\n255\\n');f.write(data)
  with open(path+'.json','w') as f:
   f.write(_hr_json.dumps({'pose':self.snapshot(),'corners':self.used_corners,'raw_cube':self.result.T_camera_cube_raw,'frame_id':frame_id,'ticks_ms':stamp}))
  _hr_count+=1
 except Exception as error:
  _hr_error=str(error)
 if _hr_count>=FRAME_COUNT or _hr_error is not None:
  _hr_module.CubePoseRuntime.process=_hr_original
 return result
_hr_module.CubePoseRuntime.process=_hr_process
'''.replace('PREFIX',prefix).replace('FRAME_COUNT',str(frame_count))
    if port is None:
        port=serial.Serial(port=None,baudrate=115200,timeout=.1,write_timeout=2)
        port.dtr=False;port.rts=False;port.port=port_name
        connection = port
    else:
        connection = nullcontext(port)
    with connection:
        manifest = {'schema_version': 1, 'status': 'capturing',
                    'captured_at_utc': datetime.now(timezone.utc).isoformat(),
                    'frame_count': frame_count,
                    'execution_allowed': False, 'deployment_sha256': {}, 'files': {},
                    'calibration_sha256': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                           for p in (MODEL_PATH, INTRINSICS, BOARD)}}
        # Verify the code/config on the board before installing the temporary
        # image reader; disk hashes and live calibration values are both kept.
        for name in ('cube_pose_config.py', 'vision_geometry.py',
                     'cube_pose_runtime.py', 'marker_pose.py'):
            expected = hashlib.sha256((ROOT/'canmv'/name).read_bytes()).hexdigest()
            digest = remote("import hashlib,ubinascii; _p6hf=open('/sdcard/%s','rb'); print('HEIGHT_CHECK=',repr(ubinascii.hexlify(hashlib.sha256(_p6hf.read()).digest()).decode())); _p6hf.close(); del _p6hf" % name)
            if digest != expected:
                raise ValueError('Board code/config mismatch: '+name)
            manifest['deployment_sha256'][name] = digest
        runtime = remote("import cube_pose_config as _p6cfg,vision_geometry as _p6geo,config as _p6cam; print('HEIGHT_CHECK=',{'marker_size_mm':_p6cfg.MARKER_SIZE_MM,'cube_size_mm':_p6cfg.CUBE_SIZE_MM,'tag_family':_p6cfg.TAG_FAMILY,'tag_id':_p6cfg.TAG_ID,'marker_face':_p6cfg.MARKER_FACE,'marker_offset_mm':_p6cfg.MARKER_OFFSET_MM,'marker_inplane_rot_deg':_p6cfg.MARKER_INPLANE_ROT_DEG,'corner_order':_p6cfg.CORNER_ORDER,'image':[_p6cam.PROC_W,_p6cam.PROC_H,_p6cam.ROTATE_180],'camera_matrix':_p6geo.CAMERA_MATRIX,'dist_coeffs':_p6geo.DIST_COEFFS}); del _p6cfg,_p6geo,_p6cam")
        from canmv import cube_pose_config as cfg
        local = {key: getattr(cfg, key.upper()) for key in
                 ('marker_size_mm','cube_size_mm','tag_family','tag_id','marker_face',
                  'marker_offset_mm','marker_inplane_rot_deg','corner_order')}
        model = read_json(MODEL_PATH)
        local.update(image=[400,240,True], camera_matrix=model['camera_matrix'],
                     dist_coeffs=model['dist_coeffs'])
        if json.dumps(runtime,sort_keys=True) != json.dumps(local,sort_keys=True):
            # MicroPython may print fewer decimal places than stored doubles.
            for key in local:
                if key in ('camera_matrix','dist_coeffs'):
                    if not np.allclose(runtime[key], local[key], rtol=1e-6, atol=1e-7):
                        raise ValueError('Live camera intrinsics mismatch: '+key)
                elif json.dumps(runtime[key]) != json.dumps(local[key]):
                    raise ValueError('Live cube configuration mismatch: '+key)
        manifest['runtime_configuration'] = runtime
        initial=remote("import os,sys,dummy_controller as dc; _hr_vs=sys.modules.get('vision_service'); print('HEIGHT_CHECK=',{'dummy':dc.get_controller().state,'offline':'offline_motion_test.running' in os.listdir('/sdcard'),'vision':_hr_vs.get_service().status(log=False)['state'] if _hr_vs else None,'joints':dc.joint_angles(True,60)})")
        if initial['dummy']!='READY' or initial['offline'] or initial['vision']!='RUNNING':
            raise RuntimeError('Capture requires READY, RUNNING, no offline task')
        directory.mkdir(parents=True,exist_ok=True)
        (directory/'capture_manifest.json').write_text(
            json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
        installed=False;finished=False
        try:
            command(port,'exec('+ascii(source)+')');installed=True
            deadline=time.monotonic()+45
            while time.monotonic()<deadline:
                time.sleep(1)
                count,error=remote("print('HEIGHT_CHECK=',(_hr_count,_hr_error))")
                if error: raise RuntimeError(error)
                if count>=frame_count:finished=True;break
            if not finished:raise RuntimeError('Raw capture timed out')
            after=remote("print('HEIGHT_CHECK=',dc.joint_angles(True,60))")
            directory.mkdir(parents=True,exist_ok=True)
            (directory/'joints.json').write_text(json.dumps({'before':initial['joints'],'after':after},indent=2),encoding='utf-8')
            for number in range(1,frame_count+1):
                name=prefix+'_%04d'%number
                path='/sdcard/calibration_frames/'+name+'.pgm'
                command(port,"import ubinascii,hashlib; _hr_f=open(%r,'rb'); _hr_data=_hr_f.read(); _hr_f.close()"%path)
                size=remote("print('HEIGHT_CHECK=',len(_hr_data))")
                if size!=96015:raise ValueError('Unexpected grayscale image size')
                data=bytearray()
                for offset in range(0,size,4096):
                    data.extend(bytes.fromhex(remote("print('HEIGHT_CHECK=',repr(ubinascii.hexlify(_hr_data[%d:%d]).decode()))"%(offset,offset+4096))))
                digest=remote("print('HEIGHT_CHECK=',repr(ubinascii.hexlify(hashlib.sha256(_hr_data).digest()).decode()))")
                if hashlib.sha256(data).hexdigest()!=digest:raise ValueError('Download hash mismatch')
                (directory/(name+'.pgm')).write_bytes(data)
                download_file(port,'/sdcard/calibration_frames/'+name+'.json',directory,chunk_bytes=2048)
                emit('原图已校验 %d/%d' % (number,frame_count))
            for path in sorted(directory.iterdir()):
                if path.suffix in ('.pgm','.json') and path.name != 'capture_manifest.json':
                    manifest['files'][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
            manifest['status'] = 'complete'
            (directory/'capture_manifest.json').write_text(
                json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
        finally:
            if installed:
                command(port,"_hr_module.CubePoseRuntime.process=_hr_original; print('HEIGHT_RESTORED=',True)")
                # Do not delete globals while a slow capture callback might still be running.
                if finished:
                    cleanup = "for k in ('_hr_module','_hr_json','_hr_original','_hr_count','_hr_error','_hr_process','_hr_f','_hr_data','_hr_vs'):\n globals().pop(k,None)"
                    command(port,'exec('+ascii(cleanup)+"); print('HEIGHT_CLEANED=',True)")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory',type=Path,required=True)
    p.add_argument('--capture-port')
    p.add_argument('--min-board-markers', type=int, default=8,
                   help='Default 8; using 4 is only for restricted-view diagnostics')
    args=p.parse_args()
    if args.capture_port:capture(args.capture_port,args.directory)
    result=analyze(args.directory, args.min_board_markers)
    destination=args.directory/'height_report.json'
    destination.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    for k in ('old_chain_bottom_center_mm','same_frame_bottom_center_mm','same_frame_lowest_corner_mm'):
        print(k,result[k])
    print('DIAGNOSTIC_ONLY',destination)


if __name__=='__main__':main()
