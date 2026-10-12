"""Offline paper-plane spatial holdout audit. Never opens hardware or changes calibration."""
import json
import hashlib
import sys
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from tools.calibration.board_model import load_board_manifest, make_board, make_dictionary
from tools.calibration.estimate_board_pose import _board_points_by_id
from tools.grasp.cube_localization import _camera_transform, MODEL_PATH

OUT = Path(__file__).resolve().parent
DATA = ROOT / 'calibration_data/cube_pose'
INTR = ROOT / 'calibration_data/results/camera_intrinsics.json'
MANIFEST = ROOT / 'calibration_data/board/apriltag_36h11_5x6_a4.json'
intr = json.loads(INTR.read_text(encoding='utf-8'))
manifest = load_board_manifest(MANIFEST)
model = json.loads(MODEL_PATH.read_text(encoding='utf-8'))
K = np.array(intr['camera_matrix'], float)
D = np.array(intr['dist_coeffs'], float)
points = _board_points_by_id(make_board(manifest['board']))

def stat(values):
    a = np.asarray(values, float)
    return dict(min=float(a.min()), max=float(a.max()), mean=float(a.mean()), std=float(a.std()))

def solve(obj, img):
    obj, img = np.asarray(obj, float), np.asarray(img, float)
    ok, rv, tv = cv2.solvePnP(obj,img,K,D,flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('PnP failed')
    rv,tv=cv2.solvePnPRefineLM(obj,img,K,D,rv,tv)
    T=np.eye(4); T[:3,:3]=cv2.Rodrigues(rv)[0]; T[:3,3]=tv.ravel()
    return T,rv,tv

def ray_intersections(T, img):
    rays=np.column_stack([cv2.undistortPoints(np.asarray(img,float).reshape(-1,1,2),K,D).reshape(-1,2),np.ones(len(img))])
    # board plane in camera: normal . X = normal . translation
    normal=T[:3,2]
    scale=(normal@T[:3,3])/(rays@normal)
    cam=rays*scale[:,None]
    return (np.linalg.inv(T)@np.column_stack([cam,np.ones(len(cam))]).T).T[:,:3]

report={'mode':'offline_diagnostic_only','execution_allowed':False,'calibration_changed':False,
        'evidence_kind':'spatial paper-marker holdout, not physical cube repositioning',
        'inputs_sha256':{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (INTR,MANIFEST,MODEL_PATH)},
        'frames':[]}
for folder in ('height_diagnosis_clear_20261009','height_diagnosis_clear_cube_20261009'):
    joints=json.loads((DATA/folder/'joints.json').read_text(encoding='utf-8'))
    q=(np.array(joints['before'])+np.array(joints['after']))/2
    old_board_camera=np.linalg.inv(np.array(model['T_base_board']))@_camera_transform(q,model)
    for file in sorted((DATA/folder).glob('*.pgm')):
        im=cv2.imread(str(file),cv2.IMREAD_GRAYSCALE)
        for method,cvmethod in [('subpix',cv2.aruco.CORNER_REFINE_SUBPIX),('apriltag',cv2.aruco.CORNER_REFINE_APRILTAG)]:
            param=cv2.aruco.DetectorParameters();param.cornerRefinementMethod=cvmethod
            detector=cv2.aruco.ArucoDetector(make_dictionary(manifest['board']['dictionary']),param)
            corners,ids,_=detector.detectMarkers(im)
            found={int(k):np.asarray(c).reshape(4,2) for k,c in zip(ids.ravel(),corners) if int(k) in points}
            keys=sorted(found)
            def selected(ks):
                return np.concatenate([points[k] for k in ks]),np.concatenate([found[k] for k in ks])
            obj,img=selected(keys)
            full,rv,tv=solve(obj,img)
            pred=cv2.projectPoints(obj,rv,tv,K,D)[0].reshape(-1,2)
            # Do not extrapolate the audit to unseen paper. Use detected tag centres/corners.
            evaluation=np.concatenate([obj,np.stack([points[k].mean(axis=0) for k in keys])])
            homogeneous=np.column_stack([evaluation,np.ones(len(evaluation))])
            mapped=(old_board_camera@full@homogeneous.T).T
            row={'folder':folder,'image':file.name,'sha256':hashlib.sha256(file.read_bytes()).hexdigest(),
                 'method':method,'ids':keys,'marker_count':len(keys),
                 'visible_board_xy_bounds_mm':[obj[:,:2].min(axis=0).tolist(),obj[:,:2].max(axis=0).tolist()],
                 'full_fit_rms_px':float(np.sqrt(np.mean(np.sum((pred-img)**2,axis=1)))),
                 'old_chain_paper_height_mm':stat(-mapped[:,2]),
                 'old_chain_paper_tag_centers':[{ 'id':k,'board_xy_mm':points[k].mean(axis=0)[:2].tolist(),
                    'height_mm':float(-(old_board_camera@full@np.r_[points[k].mean(axis=0),1])[2])} for k in keys],
                 'holdouts':[]}
            splits={
                'checkerboard_even':[k for k in keys if (k//5+k%5)%2==0],
                'checkerboard_odd':[k for k in keys if (k//5+k%5)%2==1],
                'left_columns':[k for k in keys if k%5<=2],
                'right_columns':[k for k in keys if k%5>=3],
                'upper_rows':[k for k in keys if k//5<=2],
                'lower_rows':[k for k in keys if k//5>=3]}
            splits.update({'leave_out_%02d'%k:[j for j in keys if j!=k] for k in keys})
            for name,train in splits.items():
                test=[k for k in keys if k not in train]
                if len(train)<4 or not test:
                    continue
                train_obj,train_img=selected(train);test_obj,test_img=selected(test)
                T,rv,tv=solve(train_obj,train_img)
                predicted=cv2.projectPoints(test_obj,rv,tv,K,D)[0].reshape(-1,2)
                residual=np.linalg.norm(predicted-test_img,axis=1)
                board_estimate=ray_intersections(T,test_img)
                xyerror=np.linalg.norm(board_estimate[:,:2]-test_obj[:,:2],axis=1)
                relative=np.linalg.inv(full)@T
                # Plane disagreement evaluated on detected paper; no test measurements enter fit.
                plane_z=(relative@homogeneous.T).T[:,2]
                row['holdouts'].append({'name':name,'train_ids':train,'test_ids':test,
                    'heldout_rms_px':float(np.sqrt(np.mean(residual**2))),
                    'heldout_max_px':float(residual.max()),'heldout_ray_plane_xy_error_mm':stat(xyerror),
                    'plane_delta_over_visible_points_mm':stat(plane_z),
                    'normal_delta_deg':float(np.degrees(np.arccos(np.clip(relative[2,2],-1,1))))})
            report['frames'].append(row)

for method in ('subpix','apriltag'):
    frames=[x for x in report['frames'] if x['method']==method]
    holds=[h for x in frames for h in x['holdouts']]
    report[method+'_summary']={
        'frame_count':len(frames),'full_fit_rms_px':stat([x['full_fit_rms_px'] for x in frames]),
        'old_chain_paper_height_mm':{'min':min(x['old_chain_paper_height_mm']['min'] for x in frames),
                                     'max':max(x['old_chain_paper_height_mm']['max'] for x in frames)},
        'holdout_count':len(holds), 'holdout_rms_px':stat([x['heldout_rms_px'] for x in holds]),
        'max_heldout_point_px':max(x['heldout_max_px'] for x in holds),
        'max_heldout_xy_error_mm':max(x['heldout_ray_plane_xy_error_mm']['max'] for x in holds),
        'max_plane_disagreement_mm':max(max(abs(x['plane_delta_over_visible_points_mm']['min']),abs(x['plane_delta_over_visible_points_mm']['max'])) for x in holds)}
report['limitations']=[
    '同一打印纸、同一内参的空间留出验证不能检出共同尺度误差或纸面翘曲的绝对真值。',
    '使用不同训练标记对未参与拟合的标记预测，可检出局部坏角点与分布敏感性；不是新摆位的实体方块精度验收。',
    '当前固定关节姿态不能将相机手眼、关节零位、FK 参数和纸板基座关系各自辨识。',
    '报告在可见标签区域内计算；不可外推到板外、不同相机位姿或更高物体。']
historical={}
for prefix,keys in [('t2',['ruler5cm_mid','ruler0cm_end','away0_start','away50_end','toward0_return']),
                    ('t5',['height0','height50','height100'])]:
    for key in keys:
        path=ROOT/('cube_pose_'+prefix+'_'+key+'_20261007.log')
        xyz=[]
        for line in path.read_text(encoding='utf-8',errors='replace').splitlines():
            parts=line.split(',')
            if len(parts)>=11 and parts[0]=='POSE' and parts[3]=='FOUND':
                xyz.append([float(v) for v in parts[5:8]])
        historical[key]={'file':path.name,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                         'found_samples':len(xyz),'all_found_mean_camera_xyz_mm':np.mean(xyz,axis=0).tolist()}
report['historical_relative_scale']={'aggregation':'all FOUND rows; no warmup removal; means are not independent exposure samples',
                                    'samples':historical,'segments':[]}
for start,end,distance in [('ruler5cm_mid','ruler0cm_end',50),('away0_start','away50_end',50),
                           ('away50_end','toward0_return',50),('height0','height50',50),
                           ('height50','height100',50),('height0','height100',100)]:
    delta=np.array(historical[end]['all_found_mean_camera_xyz_mm'])-historical[start]['all_found_mean_camera_xyz_mm']
    measured=float(np.linalg.norm(delta))
    report['historical_relative_scale']['segments'].append({'start':start,'end':end,'ruler_reference_mm':distance,
        'delta_camera_xyz_mm':delta.tolist(),'estimated_3d_displacement_mm':measured,
        'relative_error_percent':100*(measured/distance-1)})
# Geometry sanity check: ray-plane intersection must invert noiseless projections.
synthetic_points=np.array([[50.,20.,0.],[110.,100.,0.],[170.,200.,0.]])
synthetic_img=cv2.projectPoints(synthetic_points,cv2.Rodrigues(full[:3,:3])[0],full[:3,3],K,D)[0].reshape(-1,2)
check=float(np.max(np.abs(ray_intersections(full,synthetic_img)-synthetic_points)))
if check>1e-5:
    raise AssertionError('Ray-plane roundtrip failed')
report['geometry_sanity_check_max_mm']=check
(OUT/'plane_audit.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
print(json.dumps({k:v for k,v in report.items() if k.endswith('_summary')},indent=2))
