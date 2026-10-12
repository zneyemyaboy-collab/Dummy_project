"""Refine X and B with training corner reprojections; keep intrinsics fixed."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.calibration.solve_relative_eye_in_hand import encode, decode, evaluate
from tools.calibration.dummy_fk import forward_kinematics
from tools.calibration.board_model import load_board_manifest, make_board, make_dictionary


def load(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def refine(root):
    data = load(root / 'eye_in_hand_candidate.json')
    intr = load(root / 'camera_intrinsics_candidate.json')
    K, D = np.array(intr['camera_matrix']), np.array(intr['dist_coeffs'])
    X, B = np.array(data['T_wrist_camera']), np.array(data['T_base_board'])
    manifest = load_board_manifest(ROOT / 'calibration_data/board/apriltag_36h11_5x6_a4.json')
    board = make_board(manifest['board'])
    objects = {int(i): np.asarray(o, dtype=float) for i, o in zip(board.getIds(), board.getObjPoints())}
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    detector = cv2.aruco.ArucoDetector(make_dictionary(manifest['board']['dictionary']), parameters)
    fit, samples = [], []
    names = {s['name'] for s in data['samples']}
    for p in sorted((root / 'fresh_batch').glob('sample_*.json')):
        record = load(p)
        name = Path(record['image']).stem
        if name not in names:
            continue
        metadata = load(record['metadata'])
        M = np.asarray(forward_kinematics(metadata['joints_deg'])['T_base_wrist_before_j6'])
        pose = load(root / 'fresh_batch' / (name + '_pose.json'))
        samples.append(dict(name=name, role=record['role'], T_base_mount=M,
                            T_camera_board=np.array(pose['T_camera_board'])))
        if record['role'] != 'fit':
            continue
        frame = cv2.imread(record['image'])
        corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        obj = np.concatenate([objects[int(i)] for i in ids.ravel()])
        uv = np.concatenate(corners).reshape(-1, 2)
        fit.append((M, obj, uv))

    def residual(v):
        X, B = decode(v[:6]), decode(v[6:])
        result = []
        for M, obj, uv in fit:
            C = np.linalg.inv(M @ X) @ B
            rvec, _ = cv2.Rodrigues(C[:3, :3])
            predicted, _ = cv2.projectPoints(obj, rvec, C[:3, 3], K, D)
            result.extend((predicted.reshape(-1, 2) - uv).ravel())
        return np.asarray(result)

    initial = np.r_[encode(X), encode(B)]
    before = residual(initial)
    opt = least_squares(residual, initial, loss='soft_l1', f_scale=.7,
                        max_nfev=300, xtol=1e-11, ftol=1e-11, gtol=1e-11)
    if not opt.success:
        raise RuntimeError('Pixel optimization failed')
    Xn, Bn = decode(opt.x[:6]), decode(opt.x[6:])
    singular = np.linalg.svd(opt.jac, compute_uv=False)
    condition = float(singular[0] / singular[-1])
    result = dict(status='candidate_only', fit_only_pixel_refinement=True,
                  optimizer_success=bool(opt.success), scaled_jacobian_condition=condition,
                  T_wrist_camera=Xn.tolist(), T_base_board=Bn.tolist(),
                  fit_pixel_rms_before=float(np.sqrt(np.mean(before ** 2) * 2)),
                  fit_pixel_rms_after=float(np.sqrt(np.mean(residual(opt.x) ** 2) * 2)),
                  handeye_translation_change_mm=float(np.linalg.norm(Xn[:3, 3] - X[:3, 3])),
                  samples=evaluate(samples, Xn, Bn),
                  previous_solution=str(root / 'eye_in_hand_candidate.json'))
    (root / 'eye_in_hand_pixel_candidate.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))
    return result


if __name__ == '__main__':
    refine(Path(sys.argv[1]))
