"""近距离贴底方块的生产检测/跟踪回归；不等同于板端实物验收。"""

import unittest
from unittest.mock import patch

import test_vision_pipeline as fixtures
from test_vision_pipeline import cfg, Clock, Blob, Image, Stats, select_target
from test_vision_mask_boundary import MaskedImage, OSD
from test_vision_occlusion import PartialBlob


class BottomEdgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.IntegrationTests.setUpClass()
        cls.Detector = fixtures.IntegrationTests.Detector

    def setUp(self):
        with patch.object(self.Detector, "_init_camera"):
            self.detector = self.Detector()
        self.clock = Clock()
        self.detector.tracker.clock = self.clock

    def frames(self, img, n=1):
        result = []
        for _ in range(n):
            result = self.detector.detect(img, self.clock())
            self.clock.advance()
        return result

    def yellow(self):
        # yellow_miss_0001.jpg:黄色约x128..226/y147..239，底面超出画面。
        # 用代表性连通域验证几何/采色路径，LAB与像素数不冒充实测值。
        return MaskedImage(blobs=[Blob(128, 147, 99, 93, 8000)])

    def test_bottom_clip_is_confirmed_with_unmasked_evidence_not_grasp_coordinates(self):
        img = self.yellow()
        self.assertEqual(self.frames(img, 4), [])
        item = self.frames(img)[0]
        self.assertEqual(item["color"], "YELLOW")
        self.assertEqual(item["stable_state"], "OCCLUDED")
        self.assertTrue(item["fresh"])
        self.assertTrue(item["partial_seed"])
        self.assertEqual(item["roi_truncated_sides"], ("bottom",))
        self.assertFalse(item["full_center_known"])
        self.assertIsNone(item["last_full_observed_timestamp_ms"])
        self.assertFalse(item["eligible_for_selection"])
        self.assertFalse(item["planning_ready"])
        self.assertIsNone(select_target([item]))
        for roi in img.calls:
            self.assertGreaterEqual(roi[1], 210)
            self.assertLessEqual(roi[1] + roi[3], cfg.PROC_H)
        continued = self.frames(img, 40)[0]
        self.assertEqual(continued["track_id"], item["track_id"])
        self.assertEqual(self.detector.diagnostics()["bottom_edge_tracks"], 1)
        self.assertLessEqual(self.detector.diagnostics()["statistics_calls"], 45)
        self.detector.osd = OSD()
        self.detector.draw([continued], 12)
        self.assertEqual(len(self.detector.osd.rectangles), 1)

    def test_high_chroma_seed_can_start_at_bottom_without_mask_overlap(self):
        for color in cfg.PARTIAL_SEED_COLORS:
            with patch.object(self.Detector, "_init_camera"):
                self.detector = self.Detector()
            img = Image(lab=cfg.COLOR_CENTERS[color], blobs=[Blob(230, 210, 40, 30, 1000)])
            result = self.frames(img, 5)
            self.assertEqual(len(result), 1)
            self.assertEqual(result[0]["color"], color)
            self.assertFalse(result[0]["planning_ready"])

    def test_other_borders_outside_corridor_noise_and_skin_remain_rejected(self):
        boxes = [
            Blob(50, 200, 40, 40, 1200),  # 不在夹爪走廊
            Blob(270, 200, 40, 40, 1200),
            Blob(1, 200, 40, 40, 1200),  # 左/下角
            Blob(150, 8, 40, 40, 1200),  # 顶边
            Blob(360, 120, 40, 40, 1200),  # 右边
            Blob(150, 225, 30, 15, 400),  # 太小的贴底残片
            Blob(110, 130, 160, 110, 16000),  # 大面积背景
            Blob(150, 220, 40, 25, 800),  # 超出图像的损坏几何
            PartialBlob(150, 210, 40, 30, 900, solidity=.2),
        ]
        for blob in boxes:
            with self.subTest(box=blob.box):
                self.assertEqual(self.frames(Image(blobs=[blob]), 6), [])
        skin = Image(lab=cfg.COLOR_CENTERS["SKIN"], blobs=[Blob(150, 200, 40, 30, 1000)])
        self.assertEqual(self.frames(skin, 6), [])

    def test_color_contamination_or_variance_cannot_use_bottom_exception(self):
        class BadImage(MaskedImage):
            def get_statistics(self, roi):
                return Stats(cfg.COLOR_CENTERS["YELLOW"], (10, 30, 30))
        self.assertEqual(self.frames(BadImage(blobs=self.yellow().blobs), 6), [])
        # 肤色及无色背景不能因几何像方块而进入新路径。
        for lab in (cfg.COLOR_CENTERS["SKIN"], (45, 0, 0)):
            self.assertEqual(self.frames(MaskedImage(lab=lab, blobs=self.yellow().blobs), 6), [])

    def test_seed_confirmation_breaks_on_missing_frame_and_full_recovery_keeps_id(self):
        img = Image(blobs=[Blob(150, 210, 40, 30, 1000)])
        self.frames(img, 4)
        self.detector.update_tracking([], self.clock())
        self.clock.advance()
        self.assertEqual(self.frames(img, 4), [])
        partial = self.frames(img)[0]
        full_img = Image(blobs=[Blob(150, 207, 40, 29, 1050)])
        for state in ("RECOVER", "RECOVER", "TRACK"):
            item = self.frames(full_img)[0]
            self.assertEqual(item["track_id"], partial["track_id"])
            self.assertEqual(item["stable_state"], state)
            self.assertFalse(item.get("is_partial", False))
        self.assertTrue(self.frames(full_img, 2)[0]["planning_ready"])

    def test_full_reference_continues_at_bottom_and_lost_evidence_expires(self):
        full_img = Image(blobs=[Blob(150, 207, 40, 29, 1050)])
        full = self.frames(full_img, 5)[0]
        part = self.frames(Image(blobs=[Blob(150, 210, 40, 30, 1000)]))[0]
        self.assertEqual(part["track_id"], full["track_id"])
        self.assertTrue(part["full_center_known"])
        self.assertEqual(part["center_x"], full["center_x"])
        self.assertFalse(part["planning_ready"])
        self.clock.advance(cfg.TRACK_LOST_MAX_MS + 1)
        self.assertEqual(self.detector.update_tracking([], self.clock()), [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
