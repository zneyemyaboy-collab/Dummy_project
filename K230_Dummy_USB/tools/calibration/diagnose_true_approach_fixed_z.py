#!/usr/bin/env python3
"""Offline fixed-Z approach feasibility, using temporary local PnP only."""
import json
import numpy as np
from scipy.optimize import minimize, least_squares
from scipy.optimize._numdiff import approx_derivative
import diagnose_fixed_z_observation as d
import diagnose_fixed_z_local_view as l

START=np.array([8.590219,53.43549,48.90854,2.751609,45.86316,1.146094])
MOVE=[0,2,3,4]
TOP=(d.BOARD@[91,53,-25,1])[:3]


def decode(v):
    q=START.copy();q[MOVE]=v
    return q


def metrics(q):
    f,g,tip,_=d.geometry(q)
    cam=l.camera(q)
    uv,_=d.project(cam,[91,53,-25])
    corners=np.array([d.project(cam,[x,y,z])[0] for x in [78.5,103.5] for y in [40.5,65.5] for z in [-25,0]])
    return {
        'joints_deg':q.tolist(),
        'joint_delta_deg':(q-START).tolist(),
        'firmware_tcp_base_mm':f['position_mm'],
        'provisional_grasp_center_base_mm':g.tolist(),
        'temporary_local_camera_origin_base_mm':cam[:3,3].tolist(),
        'camera_to_id7_top_distance_mm':float(np.linalg.norm(cam[:3,3]-TOP)),
        'firmware_tcp_to_id7_xy_distance_mm':float(np.linalg.norm(np.array(f['position_mm'])[:2]-TOP[:2])),
        'grasp_center_to_id7_xy_distance_mm':float(np.linalg.norm(g[:2]-TOP[:2])),
        'temporary_local_top_center_pixel':uv.tolist(),
        'temporary_local_full_cube_pixel_bounds':[*corners.min(axis=0).tolist(),*corners.max(axis=0).tolist()],
        'assumed_fingertip_board_clearance_mm':float(-(np.linalg.inv(d.BOARD)@np.r_[tip,1])[2]),
        'execution_allowed':False,
    }


def solve(limit,grasp_must_approach):
    baseline=metrics(START)
    z0=np.array([baseline['firmware_tcp_base_mm'][2],baseline['provisional_grasp_center_base_mm'][2]])
    def heights(v):
        f,g,_,_=d.geometry(decode(v))
        return np.array([f['position_mm'][2],g[2]])-z0
    objective=lambda v: metrics(decode(v))['camera_to_id7_top_distance_mm']
    cons=[{'type':'eq','fun':heights}]
    if grasp_must_approach:
        cons.append({'type':'ineq','fun':lambda v:baseline['grasp_center_to_id7_xy_distance_mm']-metrics(decode(v))['grasp_center_to_id7_xy_distance_mm']})
    result=minimize(objective,START[MOVE],method='SLSQP',
                    bounds=list(zip(START[MOVE]-limit,START[MOVE]+limit)),constraints=cons,
                    options={'ftol':1e-11,'maxiter':600})
    value=metrics(decode(result.x))
    value['max_per_axis_delta_deg']=float(np.max(abs(result.x-START[MOVE])))
    value['bounded_delta_deg']=limit
    value['requires_grasp_center_not_further_from_id7']=grasp_must_approach
    value['camera_distance_decrease_mm']=baseline['camera_to_id7_top_distance_mm']-value['camera_to_id7_top_distance_mm']
    value['height_errors_mm']=heights(result.x).tolist()
    value['opt_success']=bool(result.success)
    value['message']=str(result.message)
    return value


def solve_fw_only(limit):
    move=[0,2,4]
    baseline=metrics(START)
    z0=baseline['firmware_tcp_base_mm'][2]
    def trial(v):
        q=START.copy();q[move]=v
        return q
    def height(v):
        return metrics(trial(v))['firmware_tcp_base_mm'][2]-z0
    result=minimize(lambda v:metrics(trial(v))['camera_to_id7_top_distance_mm'],
                    START[move],method='SLSQP',bounds=list(zip(START[move]-limit,START[move]+limit)),
                    constraints=[{'type':'eq','fun':height}],
                    options={'ftol':1e-11,'maxiter':600})
    value=metrics(trial(result.x))
    value['max_per_axis_delta_deg']=float(np.max(abs(result.x-START[move])))
    value['bounded_delta_deg']=limit
    value['constraint_comparison_only']='firmware TCP Z only; provisional grasp center and fingertip Z not fixed'
    value['camera_distance_decrease_mm']=baseline['camera_to_id7_top_distance_mm']-value['camera_to_id7_top_distance_mm']
    value['firmware_height_error_mm']=height(result.x)
    value['grasp_center_height_change_mm']=value['provisional_grasp_center_base_mm'][2]-baseline['provisional_grasp_center_base_mm'][2]
    tip0=d.geometry(START)[2]
    value['fingertip_base_z_change_mm']=float(d.geometry(trial(result.x))[2][2]-tip0[2])
    value['opt_success']=bool(result.success)
    return value


def main():
    initial=metrics(START)
    def vals(v):
        m=metrics(decode(v))
        return np.r_[m['firmware_tcp_base_mm'][2],m['provisional_grasp_center_base_mm'][2],m['temporary_local_top_center_pixel'],m['camera_to_id7_top_distance_mm']]
    J=approx_derivative(vals,START[MOVE],method='3-point')
    result={
        'mode':'offline_true_approach_feasibility_only',
        'temporary_local_pnp_only':True,
        'pnp_tags':6,
        'pnp_calibration_accepted':False,
        'height_constraint':'Both firmware TCP and provisional grasp center base Z remain at current measured-model values',
        'held_axes':[2,6],
        'gripper_pulse_us_unchanged':2000,
        'start':initial,
        'id7_top_center_base_mm':TOP.tolist(),
        'jacobian_rows_fwZ_graspZ_u_v_camdist_cols_J1_J3_J4_J5':J.tolist(),
        'four_constraints_jacobian_singular_values':np.linalg.svd(J[:4],compute_uv=False).tolist(),
        'four_constraints_jacobian_condition':float(np.linalg.cond(J[:4])),
        'candidates':[solve(lim,grasp) for lim in [1.,2.] for grasp in [False,True]],
        'firmware_tcp_z_only_comparison':[solve_fw_only(lim) for lim in [1.,2.]],
        'execution_allowed':False,
        'hardware_commands_sent':False,
        'automatic_grasp_enabled':False,
        'complete_collision_envelope_verified':False,
    }
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
