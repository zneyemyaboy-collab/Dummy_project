"""合成标定板和方块，检查接触棱投影方向、相机求解和退化输入。"""

import cv2
import numpy as np

from tools.calibration.refine_top_from_cubes import camera, edge_residual, red_edge, refine


def synthetic_scene():
    k, d = camera([860., .753, 319.5, 239.5, .056])
    xy = np.array([[x, y] for x in np.linspace(0, 182, 10) for y in np.linspace(0, 220, 12)])
    obj = np.column_stack((xy, np.zeros(len(xy))))
    t = np.array([-95., -89., 480.])
    views = []
    for rv in ([.39, -.06, 0.], [.09, -.34, .05], [-.36, .18, .1], [-.2, .25, -.24]):
        r = np.array(rv)
        views.append((obj, cv2.projectPoints(obj, r, t, k, d)[0][:, 0]))
    r = np.array([.39, -.06, 0.])
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = cv2.Rodrigues(r)[0], t
    base = obj[::6].copy()
    bottom = cv2.projectPoints(base, r, t, k, d)[0][:, 0]
    base[:, 2] = -25.
    top = cv2.projectPoints(base, r, t, k, d)[0][:, 0]
    obs = [dict(top=p, bottom=b, normal=[0, -1]) for p, b in zip(top, bottom)]
    return k, d, transform, views, obs


def test_top_face_is_negative_board_z_and_edge_direction_is_unconstrained():
    k, d, t, _, obs = synthetic_scene()
    for row in obs:
        row["bottom"][0] += 9  # 同一条水平边上的点，不要求是同一顶点
    np.testing.assert_allclose(edge_residual(obs, k, d, t), 0, atol=1e-5)
    assert np.median(abs(edge_residual(obs, k, d, t, height=0))) > 8


def test_shared_intrinsics_with_distinct_poses():
    k, d, _, views, obs = synthetic_scene()
    fitted, distortion = refine(views, obs)
    np.testing.assert_allclose(fitted, k, atol=.02)
    np.testing.assert_allclose(distortion, d, atol=.0001)


def test_blank_and_untextured_red_are_not_measurements():
    frame = np.zeros((480, 640, 3), np.float32)
    assert red_edge(frame, np.eye(3)) is None
    frame[180:206, 284:310, 2] = 190
    assert red_edge(frame, np.eye(3)) is None
