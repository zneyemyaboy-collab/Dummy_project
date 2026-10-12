#!/usr/bin/env python3
"""Temporary six-tag PnP observation preview, never a persisted hand-eye calibration."""
import json
import numpy as np
from scipy.optimize import least_squares
from scipy.optimize._numdiff import approx_derivative
from scipy.spatial.transform import Rotation
import diagnose_fixed_z_observation as d

ORIGINAL = d.Q0.copy()
HOLD = np.array([8.590219,53.43549,49.14352,2.751609,45.74953,1.167187])
RECOVER = np.array([8.590219,53.43549,48.90819449847621,2.751609,45.86325127887926,1.167187])
TCB = np.eye(4)
TCB[:3,:3] = Rotation.from_rotvec([-0.21112242067075002,-0.06556214496319374,-1.546973157796244]).as_matrix()
TCB[:3,3] = [-93.84583538615738,129.68080703918514,222.59202738615295]
LOCAL_CAMERA = np.linalg.inv(np.array(d.geometry(ORIGINAL)[0]['T_base_wrist_before_j6'])) @ d.BOARD @ np.linalg.inv(TCB)


def camera(q):
    return np.array(d.geometry(q)[0]['T_base_wrist_before_j6']) @ LOCAL_CAMERA


def summary(q):
    value=d.summarize(q,RECOVER)
    cam=camera(q)
    uv,depth=d.project(cam,[91,53,-25])
    corners=np.array([d.project(cam,[x,y,z])[0] for x in [78.5,103.5] for y in [40.5,65.5] for z in [-25,0]])
    value['temporary_local_expected_top_center_pixel']=uv.tolist()
    value['temporary_local_cube_pixel_bounds']=[*corners.min(axis=0).tolist(),*corners.max(axis=0).tolist()]
    value['temporary_local_camera_to_top_center_depth_mm']=float(depth)
    return value


def recovery_preview():
    original_fk,original_g,_,_=d.geometry(ORIGINAL)
    result={
        'original_joints_deg':ORIGINAL.tolist(),
        'current_hold_joints_deg':HOLD.tolist(),
        'candidate_recovered_joints_deg':RECOVER.tolist(),
        'recover_delta_from_current_deg':(RECOVER-HOLD).tolist(),
        'height_targets_mm':[original_fk['position_mm'][2],float(original_g[2])],
        'only_j3_j5_moving':True,
        'execution_allowed':False,
        'hardware_commands_sent':False,
    }
    result['simultaneous_end']=summary(RECOVER)
    return result


def main():
    move=[0,2,3,4]
    f0,g0,_,_=d.geometry(RECOVER)
    def values(v):
        q=RECOVER.copy();q[move]=v
        f,g,_,_=d.geometry(q)
        return np.r_[f['position_mm'][2],g[2],d.project(camera(q),[91,53,-25])[0]]
    J=approx_derivative(values,RECOVER[move],method='3-point')
    result={
        'mode':'offline_temporary_local_pnp_diagnostic_only',
        'pnp_tags':6,
        'pnp_rms_px':0.776596,
        'pnp_not_handeye_accepted':True,
        'T_wrist_camera_temporary_local_only':LOCAL_CAMERA.tolist(),
        'recovery':recovery_preview(),
        'current_pose_local_view_after_recovery':summary(RECOVER),
        'jacobian_rows_fwZ_graspZ_u_v_cols_J1_J3_J4_J5':J.tolist(),
        'jacobian_singular_values':np.linalg.svd(J,compute_uv=False).tolist(),
        'jacobian_condition':float(np.linalg.cond(J)),
        'candidates':[],
        'execution_allowed':False,
        'hardware_commands_sent':False,
        'automatic_grasp_enabled':False,
        'persistent_calibration_modified':False,
    }
    for uv_target in [[112,214],[115,210],[125,195]]:
        target=np.r_[f0['position_mm'][2],g0[2],uv_target]
        weights=np.array([1,1,.2,.2])
        solved=least_squares(lambda v:(values(v)-target)*weights,RECOVER[move],
                             bounds=(RECOVER[move]-[20,15,30,20],RECOVER[move]+[20,15,30,20]),
                             xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=3000)
        q=RECOVER.copy();q[move]=solved.x
        value=summary(q)
        value['pixel_target']=uv_target
        value['residual_norm']=float(np.linalg.norm(solved.fun))
        value['solve_success']=bool(solved.success and np.linalg.norm(solved.fun)<1e-5)
        value['max_joint_delta_deg']=float(np.max(abs(q-RECOVER)))
        value['requires_realtime_small_step_review']=True
        result['candidates'].append(value)
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
