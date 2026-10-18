"""标定偏差离线拟合的自检（合成数据，不访问硬件）。"""
import json
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.grasp.cube_localization import MODEL_PATH  # noqa: E402
from tools.grasp.outcome_verification import projected_cube_bbox  # noqa: E402
from tools.servo import calibration_bias_fit as cf  # noqa: E402

MODEL = json.loads(MODEL_PATH.read_text(encoding="utf-8"))
STANDOFF = np.array([5.8, 22.1, 103.8, 2.742609, 10.0, 0.0])


def synthetic(mount=None, dq=np.zeros(6)):
    samples = []
    for tag in (13, 18, 14, 4, 21, 19, 7):
        truth = cf.tag_center(tag)
        views = []
        for name, q in (("main", cf.OBSERVATION_POSE), ("standoff", STANDOFF)):
            box = cf.project_box(truth, 0.0, q + dq, MODEL, mount)
            views.append({"name": name, "q": q, "observed": cf.center(box)})
        samples.append({"tag": tag, "color": "RED", "truth": truth, "yaw": 0.0, "views": views})
    return samples


class FitTests(unittest.TestCase):
    def test_projection_matches_project_helper(self):
        xy = cf.tag_center(13)
        np.testing.assert_allclose(cf.project_box(xy, 5.0, cf.OBSERVATION_POSE, MODEL),
                                   projected_cube_bbox(xy, cf.OBSERVATION_POSE, yaw_deg=5.0), atol=1e-6)

    def test_perfect_model_has_zero_residual(self):
        res = cf.residuals("none", np.zeros(0), synthetic(), MODEL)
        self.assertLess(np.abs(res).max(), 1e-6)

    def test_known_joint_offset_is_explained_by_joint_model(self):
        dq = np.array([.2, 1.0, -.5, 0, 0, 0])
        samples = synthetic(dq=dq)
        self.assertGreater(np.abs(cf.residuals("none", np.zeros(0), samples, MODEL)).max(), 3)
        p = cf.fit("joint3", samples, MODEL)
        self.assertLess(np.abs(cf.residuals("joint3", p, samples, MODEL)).max(), .05)

    def test_known_mount_error_is_explained_by_mount_model(self):
        mount = np.array([1.0, -.5, .3, 1.0, -2.0, .5])
        samples = synthetic(mount=mount)
        p = cf.fit("mount6", samples, MODEL)
        self.assertLess(np.abs(cf.residuals("mount6", p, samples, MODEL)).max(), .1)


if __name__ == "__main__":
    unittest.main()
