"""放置落点自动验证：合成测量、判定入口、选视角（不动臂）。"""
import json
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import numpy as np  # noqa: E402

from tools.calibration import measure_place_photo as mp  # noqa: E402
from tools.calibration import place_audit as pa  # noqa: E402
from tools.calibration.replay_board_alignment import Replay  # noqa: E402


def view(x, y, size=(25.0, 25.3)):
    return {"center_mm": [x, y], "size_mm": list(size)}


class CombineTests(unittest.TestCase):
    def test_median_position_spread_and_smallest_size(self):
        result = pa.combine([view(86.0, 92.0), view(86.4, 92.2, (24.6, 26.0)), view(85.9, 93.0)])
        self.assertEqual(result["cell"], 12)
        self.assertEqual(result["error_mm"], [-5.0, 1.2])
        self.assertEqual(result["spread_mm"], [0.5, 1.0])
        self.assertEqual(result["size_mm"], 24.6)


class SummarizeTests(unittest.TestCase):
    def entry(self, cell, error, placed=None, spread=(.2, .3)):
        return {"cell": cell, "error_mm": list(error), "spread_mm": list(spread),
                "placed_at": cell if placed is None else placed}

    def test_only_landings_at_the_commanded_cell_with_a_tight_spread_count(self):
        log = {"measurements": [
            self.entry(12, (-5.0, 2.0)),
            self.entry(12, (-5.0, 2.0), placed=22),                 # 不在指令格
            self.entry(22, (-4.0, 3.0), spread=(.1, 2.0)),           # 视角差太大，这次不可信
            {"cell": 12, "error_mm": [0, 0], "spread_mm": [0, 0]},   # 只量没放
        ]}
        rows, summary = pa.summarize(log)
        self.assertEqual(rows, [(12, -5.0, 2.0)])
        self.assertEqual(summary["runs"], 1)

    def test_seventeen_is_recorded_but_not_judged(self):
        log = {"measurements": [self.entry(17, (-4.7, 2.2))]}
        rows, summary = pa.summarize(log)
        self.assertEqual(rows, [(17, -4.7, 2.2)])
        self.assertEqual(summary["ignored_cells"], [17])


class MergeTests(unittest.TestCase):
    def test_stopped_runs_add_up_to_one_verdict(self):
        def entry(cell, x):
            return {"cell": cell, "placed_at": cell, "error_mm": [x, 1.0], "spread_mm": [.2, .2]}

        with tempfile.TemporaryDirectory() as folder:
            sessions = []
            for index, entries in enumerate(([entry(12, -5.1), entry(12, -5.4), entry(17, -5.0)],
                                             [entry(22, -4.9), entry(22, -4.9), entry(4, -7.8)], [entry(4, -7.6)])):
                session = pathlib.Path(folder) / str(index)
                session.mkdir()
                (session / "audit.json").write_text(json.dumps({"measurements": entries}), encoding="utf-8")
                sessions.append(session)
            rows, summary = pa.merge_sessions(sessions)
        self.assertEqual(len(rows), 7)
        self.assertTrue(summary["verdict"].startswith("通过"))


class SequenceTests(unittest.TestCase):
    def test_each_judged_cell_is_visited_twice_from_seventeen(self):
        sequence = pa.PLACE_SEQUENCE
        for cell in mp.PREDICTIONS:
            self.assertEqual(sequence.count(cell), 2)
        self.assertEqual(sequence[0], pa.SOURCE_CELL)
        for previous, current in zip(sequence, sequence[1:]):
            self.assertTrue(pa.SOURCE_CELL in (previous, current))


class VisibilityTests(unittest.TestCase):
    def rows(self, u, v):
        return np.column_stack([u, v]).astype(float)

    def test_frame_edges_and_open_fingers_block_a_view(self):
        self.assertTrue(pa.pose_sees(self.rows([150, 240], [60, 120])))
        self.assertFalse(pa.pose_sees(self.rows([5, 100], [60, 120])))
        self.assertFalse(pa.pose_sees(self.rows([150, 240], [60, 235])))
        self.assertFalse(pa.pose_sees(self.rows([40, 120], [130, 190])))     # 左手指
        self.assertTrue(pa.pose_sees(self.rows([150, 240], [150, 200])))     # 两指之间


class WhiteBalanceTests(unittest.TestCase):
    def test_chroma_of_white_and_black_is_small_and_blue_is_large(self):
        image = np.zeros((1, 3, 3), np.uint8)
        image[0, 0], image[0, 1], image[0, 2] = (235, 235, 235), (15, 15, 15), (200, 90, 20)
        value = pa.chroma(image)[0]
        self.assertLess(value[0], 3)
        self.assertLess(value[1], 3)
        self.assertGreater(value[2], 40)


class ViewPlanTests(unittest.TestCase):
    def test_every_judged_cell_gets_two_separated_views_with_enough_tags(self):
        replay = Replay()
        for cell in (12, 22, 4, 17):
            with self.subTest(cell=cell):
                center = mp.cell_center(cell) + (-5.0, 2.0)
                views = pa.plan_views(center, replay, 2)
                self.assertEqual(len(views), 2)
                for pose in views:
                    self.assertGreaterEqual(pa.visible_tags(pose, center, replay), pa.MIN_VISIBLE_TAGS)
                gap = np.linalg.norm(pa.camera_on_paper(views[0], replay) - pa.camera_on_paper(views[1], replay))
                self.assertGreaterEqual(gap, pa.MIN_VIEW_GAP_MM)


if __name__ == "__main__":
    unittest.main()
