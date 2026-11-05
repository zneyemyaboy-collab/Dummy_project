"""放置落点的纸面 x 修正：缺文件不修、只动 x、放回原位不走修正。"""
import json
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from tools.calibration.dummy_fk import forward_kinematics  # noqa: E402
from tools.grasp import auto_grasp as ag  # noqa: E402
from tools.grasp import place_correction as pc  # noqa: E402


class Case(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = pathlib.Path(folder.name) / "place_correction.json"
        patcher = mock.patch.object(pc, "PLACE_CORRECTION_PATH", self.path)
        patcher.start()
        self.addCleanup(patcher.stop)

    def write(self, plane=(-5.0, -.02, .01), enabled=True):
        self.path.write_text(json.dumps({"enabled": enabled, "landing_error_x_mm": list(plane)}), encoding="utf-8")


class CorrectedTargetTests(Case):
    def test_missing_file_changes_nothing(self):
        self.assertEqual(pc.corrected_xy((91.0, 91.0)), (91.0, 91.0))

    def test_only_x_moves_and_against_the_landing_error(self):
        self.write()
        x, y = pc.corrected_xy((100.0, 50.0))
        self.assertAlmostEqual(x, 100.0 + 6.5)      # 落点偏 −5 − 2 + 0.5 = −6.5，目标反向挪
        self.assertEqual(y, 50.0)

    def test_switched_off_changes_nothing(self):
        self.write(enabled=False)
        self.assertEqual(pc.corrected_xy((100.0, 50.0)), (100.0, 50.0))

    def test_on_and_off_keep_the_fit(self):
        self.write(enabled=False)
        pc.set_enabled(True)
        self.assertTrue(pc.load()["enabled"])
        self.assertEqual(pc.load()["landing_error_x_mm"], [-5.0, -.02, .01])

    def test_oversized_shift_is_refused(self):
        self.write(plane=(-5.0, -.1, 0.0))
        with self.assertRaisesRegex(ValueError, "超过"):
            pc.corrected_xy((100.0, 50.0))

    def test_malformed_fit_is_refused(self):
        self.write(plane=(1.0, 2.0))
        with self.assertRaisesRegex(ValueError, "三个数"):
            pc.corrected_xy((100.0, 50.0))


class PlaceJointsTests(Case):
    def landed(self, joints):
        board = np.asarray(json.loads(ag.BOARD_PATH.read_text(encoding="utf-8"))["T_base_board"])
        return (np.linalg.inv(board) @ np.asarray(forward_kinematics(joints)["T_base_tcp"]) @ [0, 0, 125, 1])[:2]

    def test_place_target_is_shifted_by_default(self):
        self.write(plane=(-5.0, 0.0, 0.0))
        np.testing.assert_allclose(self.landed(ag.place_joints_for_board_xy((91.0, 91.0))), (96.0, 91.0), atol=.5)

    def test_put_back_where_it_was_is_not_shifted(self):
        self.write(plane=(-5.0, 0.0, 0.0))
        joints = ag.place_joints_for_board_xy((91.0, 91.0), corrected=False)
        np.testing.assert_allclose(self.landed(joints), (91.0, 91.0), atol=.5)

    def test_put_back_call_site_opts_out(self):
        source = (ROOT / "tools" / "grasp" / "auto_grasp.py").read_text(encoding="utf-8")
        self.assertIn("place_joints_for_board_xy(grip[:2], corrected=False)", source)


if __name__ == "__main__":
    unittest.main()
