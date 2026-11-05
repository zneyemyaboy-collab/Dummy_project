"""手机俯拍量落点：用真实标定纸图渲染已知相机、已知方块位置的照片，回解落点；判定标准按写在测试之前的数表。"""
import math
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from tools.calibration import measure_place_photo as mp  # noqa: E402

BOARD_PNG = ROOT / "calibration_data" / "board" / "apriltag_36h11_5x6_a4.png"
PNG_PX_PER_MM = 300 / 25.4
PAGE_LEFT_MM, PAGE_TOP_MM = 14.0, 15.0
SIZE = (2000, 1500)                 # 高、宽
FOCAL = 1500.0
BLUE, YELLOW = (200, 90, 20), (30, 200, 235)


def look_at(camera, target):
    """纸面坐标下相机在 camera、看向 target 的 (R, t)；纸面 z 朝纸里。"""
    camera, target = np.asarray(camera, float), np.asarray(target, float)
    z = (target - camera) / np.linalg.norm(target - camera)
    x = np.array([1.0, 0.0, 0.0]) - z * z[0]
    x /= np.linalg.norm(x)
    R = np.vstack([x, np.cross(z, x), z])
    return R, -R @ camera


def render(center, yaw_deg, camera, target, color=BLUE, focal=FOCAL, extra=None):
    """纸（真实标定纸图）+ 方块（顶面和朝向相机的侧面，侧面暗一些）。"""
    height, width = SIZE
    K = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1.0]])
    R, t = look_at(camera, target)
    paper = cv2.imread(str(BOARD_PNG))
    png_to_mm = np.array([[1 / PNG_PX_PER_MM, 0, -PAGE_LEFT_MM], [0, 1 / PNG_PX_PER_MM, -PAGE_TOP_MM], [0, 0, 1.0]])
    matrix = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ png_to_mm
    image = cv2.warpPerspective(paper, matrix, (width, height), flags=cv2.INTER_AREA, borderValue=(95, 100, 105))

    def project(point):
        pixel = K @ (R @ np.asarray(point, float) + t)
        return pixel[:2] / pixel[2]

    angle = math.radians(yaw_deg)
    u = np.array([math.cos(angle), math.sin(angle), 0.0])
    v = np.array([-math.sin(angle), math.cos(angle), 0.0])
    half = mp.CUBE_MM / 2
    base = np.array([center[0], center[1], 0.0])
    corners = [base + a * half * u + b * half * v for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    up = np.array([0, 0, -mp.CUBE_MM])
    for index in range(4):
        low, high = corners[index], corners[(index + 1) % 4]
        normal = np.cross(high - low, [0, 0, 1.0])
        if normal @ (np.asarray(camera) - (low + high) / 2) > 0:
            face = [project(p) for p in (low, high, high + up, low + up)]
            cv2.fillConvexPoly(image, np.round(face).astype(np.int32), tuple(int(c * .65) for c in color), cv2.LINE_AA)
    cv2.fillConvexPoly(image, np.round([project(p + up) for p in corners]).astype(np.int32), color, cv2.LINE_AA)
    if extra:
        extra(image, project)
    image = cv2.GaussianBlur(image, (3, 3), .8)
    noise = np.random.default_rng(3).normal(0, 3, image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


def measure(image, focal=FOCAL):
    with tempfile.TemporaryDirectory() as folder:
        path = pathlib.Path(folder) / "落点.jpg"
        ok, data = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])
        assert ok
        data.tofile(str(path))
        return mp.measure(path, focal_px_override=focal)


class RecoverPositionTests(unittest.TestCase):
    def assert_recovers(self, offset, cell, yaw, camera_xy, height=350.0, focal=FOCAL, color=BLUE, tolerance=.4):
        goal = mp.cell_center(cell)
        center = goal + offset
        result = measure(render(center, yaw, (camera_xy[0], camera_xy[1], -height), (*goal, 0), color), focal)
        self.assertEqual(result.cell, cell)
        np.testing.assert_allclose(result.error_mm, offset, atol=tolerance)
        return result

    def test_overhead_photo(self):
        goal = mp.cell_center(12)
        result = self.assert_recovers(np.array([-5.1, 2.0]), 12, 0.0, goal, tolerance=.25)
        self.assertAlmostEqual(result.camera_height_mm, 350, delta=5)
        self.assertLess(result.tilt_deg, 1)

    def test_off_axis_photo_shows_two_sides_and_still_measures_the_top(self):
        goal = mp.cell_center(22)
        for shift in ((60, 40), (-60, 40), (60, -40), (-60, -40)):
            with self.subTest(shift=shift):
                self.assert_recovers(np.array([-4.3, 3.0]), 22, 0.0, goal + shift)

    def test_rotated_cube(self):
        goal = mp.cell_center(12)
        for yaw in (-12.0, 7.0, 20.0):
            with self.subTest(yaw=yaw):
                result = self.assert_recovers(np.array([-5.0, 2.0]), 12, yaw, goal + (30, -25), tolerance=.5)
                self.assertAlmostEqual(result.yaw_deg, yaw, delta=1.5)

    def test_corner_cell_near_the_paper_edge(self):
        self.assert_recovers(np.array([-6.2, -1.0]), 4, 0.0, mp.cell_center(4) + (-40, 40), color=YELLOW)

    def test_wrong_focal_length_costs_little_when_the_cube_is_near_the_centre(self):
        goal = mp.cell_center(12)
        self.assert_recovers(np.array([-5.0, 2.0]), 12, 0.0, goal + (20, 20), focal=FOCAL * 1.2, tolerance=.5)
        self.assert_recovers(np.array([-5.0, 2.0]), 12, 0.0, goal + (20, 20), focal=FOCAL * .85, tolerance=.5)

    def test_warns_when_the_phone_is_far_from_overhead(self):
        goal = mp.cell_center(12)
        result = measure(render(goal, 0.0, (goal[0] + 120, goal[1], -350), (*goal, 0)))
        self.assertTrue(any("正上方" in text for text in result.warnings))

    def test_no_cube_says_so(self):
        goal = mp.cell_center(12)
        image = render(goal + 500, 0.0, (*goal, -350), (*goal, 0))
        with self.assertRaisesRegex(mp.PhotoError, "没找到方块"):
            measure(image)

    def test_blank_image_says_tags_are_missing(self):
        with self.assertRaisesRegex(mp.PhotoError, "标签"):
            measure(np.full((800, 600, 3), 200, np.uint8))

    def test_coloured_scrap_smaller_than_the_cube_is_ignored(self):
        goal = mp.cell_center(12)

        def scrap(image, project):
            corner = project((goal[0] - 60, goal[1] + 5, 0))
            cv2.circle(image, tuple(int(v) for v in corner), 12, (30, 30, 220), -1)

        center = goal + (-5.0, 2.0)
        result = measure(render(center, 0.0, (*goal, -350), (*goal, 0), extra=scrap))
        np.testing.assert_allclose(result.error_mm, (-5.0, 2.0), atol=.3)


class JudgeTests(unittest.TestCase):
    def rows(self, delta):
        return [(cell, mp.PREDICTIONS[cell]["x"] + delta, mp.PREDICTIONS[cell]["y"][0])
                for cell in (12, 12, 22, 22, 4, 4)]

    def test_all_within_tolerance_passes(self):
        self.assertTrue(mp.judge(self.rows(1.0))["verdict"].startswith("通过"))

    def test_five_of_six_passes_and_four_does_not(self):
        rows = self.rows(0.0)
        rows[0] = (12, rows[0][1] + 3.0, rows[0][2])
        self.assertTrue(mp.judge(rows)["verdict"].startswith("通过"))
        rows[1] = (12, rows[1][1] + 1.8, rows[1][2])
        self.assertTrue(mp.judge(rows)["verdict"].startswith("不明确"))

    def test_mostly_two_mm_off_fails(self):
        self.assertTrue(mp.judge(self.rows(2.5))["verdict"].startswith("不通过"))

    def test_too_few_runs_never_passes(self):
        self.assertTrue(mp.judge(self.rows(0.0)[:5])["verdict"].startswith("次数不够"))

    def test_other_cells_do_not_count(self):
        summary = mp.judge(self.rows(0.0)[:5] + [(17, -4.7, 2.2)])
        self.assertTrue(summary["verdict"].startswith("次数不够"))
        self.assertEqual(summary["ignored_cells"], [17])

    def test_y_compares_models_without_the_extrapolated_cell(self):
        rows = [(12, -5.1, 1.5), (22, -4.3, 2.8), (4, -6.2, 9.0)]
        summary = mp.judge(rows)
        self.assertEqual(summary["y_rms_mm"]["辨识链"], 0.0)
        self.assertGreater(summary["y_rms_mm"]["零点 + 连杆"], 0.5)

    def test_predictions_match_the_written_table(self):
        text = (ROOT / "docs" / "KINEMATIC_IDENTIFICATION.md").read_text(encoding="utf-8")
        self.assertIn("| 12 | −5.1 | +1.5～+2.7 |", text)
        self.assertIn("| 22 | −4.3 | +2.8～+3.5 |", text)
        self.assertIn("| 4 | −6.2 | −1.5～+0.5 |", text)
        self.assertEqual(mp.PREDICTIONS[12], {"x": -5.1, "y": (1.5, 2.7)})
        self.assertEqual(mp.PREDICTIONS[22], {"x": -4.3, "y": (2.8, 3.5)})
        self.assertEqual(mp.PREDICTIONS[4], {"x": -6.2, "y": (-1.5, 0.5)})


class ManualEntryTests(unittest.TestCase):
    def test_reads_csv_with_comments_and_chinese_commas(self):
        with tempfile.TemporaryDirectory() as folder:
            path = pathlib.Path(folder) / "落点.csv"
            path.write_text("# 格,x,y\n12,-5.0,1.8\n22，-4.1，3.0\n\n", encoding="utf-8")
            self.assertEqual(mp.read_manual(path), [(12, -5.0, 1.8), (22, -4.1, 3.0)])


if __name__ == "__main__":
    unittest.main()
