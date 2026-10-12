"""2026-09-30 红块屏蔽区边界漏检/黄色双框的生产回归。"""

import types
import unittest
from unittest.mock import patch
import test_vision_pipeline as fixtures
from test_vision_pipeline import cfg, Clock, Blob, Image, Stats, detection, copy_value, select_target
from test_vision_occlusion import PartialBlob
from vision_pipeline import overlap_fraction, unmasked_regions


class MaskedImage(Image):
    def get_statistics(self, roi):
        self.calls.append(roi)
        if any(overlap_fraction(roi, mask) > 0 for mask in cfg.ROBOT_EXCLUDE_REGIONS):
            return Stats((8, 0, 0), (20, 30, 30))
        return Stats(self.lab, (1, 1, 1))


class OSD:
    def __init__(self):
        self.rectangles, self.text = [], []

    def clear(self):
        self.rectangles.clear()

    def draw_rectangle(self, *args, **kwargs):
        self.rectangles.append((args, kwargs))

    def draw_cross(self, *args, **kwargs):
        pass

    def draw_string_advanced(self, *args, **kwargs):
        self.text.append(args)


class BoundaryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fixtures.IntegrationTests.setUpClass()
        cls.Detector = fixtures.IntegrationTests.Detector

    def setUp(self):
        with patch.object(self.Detector, '_init_camera'):
            self.detector = self.Detector()
        self.clock = Clock()
        self.detector.tracker.clock = self.clock

    def run_frames(self, img, n=5):
        result = []
        for _ in range(n):
            result = self.detector.detect(img, self.clock())
            self.clock.advance()
        return result

    def red(self):
        return MaskedImage(lab=(47, 65, 46), blobs=[PartialBlob(182, 133, 37, 31, 494, solidity=.47)])

    def test_measured_red_reacquires_without_previous_full_reference(self):
        img = self.red()
        self.assertEqual(self.run_frames(img, 4), [])
        item = self.run_frames(img, 1)[0]
        self.assertEqual(item['color'], 'RED')
        self.assertEqual(item['stable_state'], 'OCCLUDED')
        self.assertTrue(item['partial_seed'])
        self.assertTrue(item['fresh'])
        self.assertGreaterEqual(item['confidence'], cfg.PARTIAL_SEED_MIN_CONFIDENCE)
        self.assertFalse(item['full_center_known'])
        self.assertIsNone(item['last_full_observed_timestamp_ms'])
        self.assertFalse(item['eligible_for_selection'])
        self.assertFalse(item['planning_ready'])
        self.assertIsNone(select_target([item]))
        for roi in img.calls:
            self.assertEqual(overlap_fraction(roi, cfg.ROBOT_EXCLUDE_REGIONS[0]), 0)
        original_id = item['track_id']
        continued = self.run_frames(img, 40)[0]
        self.assertEqual(continued['track_id'], original_id)
        self.assertEqual(continued['stable_state'], 'OCCLUDED')
        self.assertLessEqual(self.detector.diagnostics()['statistics_calls'], 45)

    def test_measured_yellow_mask_crossing_never_draws_auxiliary_white_box(self):
        img = MaskedImage(lab=(79, -20, 80), blobs=[PartialBlob(133, 123, 41, 40, 870, solidity=.58)])
        items = self.run_frames(img)
        self.assertEqual(len(items), 1)
        self.assertEqual(items[0]['color'], 'YELLOW')
        self.detector.osd = OSD()
        self.detector.draw(items, 12)
        self.assertEqual(len(self.detector.osd.rectangles), 1)
        self.assertEqual(self.detector.osd.rectangles[0][1]['color'], cfg.COLOR_DRAW['YELLOW'])
        self.assertTrue(any('OCC/EST' in str(args) for args in self.detector.osd.text))

    def test_lost_and_new_track_at_same_block_draw_only_fresh_box(self):
        fresh = dict(detection(), track_id=2, fresh=True, missed_frames=0, stable_state='TRACK')
        lost = dict(detection(), track_id=1, fresh=False, missed_frames=5, stable_state='LOST')
        self.detector.osd = OSD()
        self.detector.draw([lost, fresh], 12)
        self.assertEqual(len(self.detector.osd.rectangles), 1)
        self.assertEqual(self.detector._display_detections([lost, fresh])[0]['track_id'], 2)

    def test_same_color_two_separate_blocks_keep_two_frames(self):
        first = dict(detection(cx=100), track_id=1, fresh=True)
        second = dict(detection(cx=200), track_id=2, fresh=True)
        self.detector.osd = OSD()
        self.detector.draw([first, second])
        self.assertEqual(len(self.detector.osd.rectangles), 2)

    def test_fully_inside_mask_remains_rejected_without_statistics(self):
        img = MaskedImage(lab=(47, 65, 46), blobs=[PartialBlob(150, 165, 37, 31, 600)])
        self.assertEqual(self.run_frames(img, 10), [])
        self.assertEqual(img.calls, [])

    def test_measured_skin_robot_body_cannot_cold_start_partial(self):
        img = MaskedImage(lab=(40, -7, -5), blobs=[Blob(144, 157, 72, 47, 2115)])
        self.assertEqual(self.run_frames(img, 10), [])
        self.assertEqual(img.calls, [])

    def test_cold_fragment_elsewhere_does_not_bypass_contour(self):
        img = MaskedImage(lab=(47, 65, 46), blobs=[PartialBlob(88, 65, 37, 31, 494, solidity=.47)])
        self.assertEqual(self.run_frames(img, 10), [])
        self.assertEqual(img.calls, [])

    def test_cold_seed_with_wrong_color_or_variance_is_rejected(self):
        for lab in ((40, -7, -5), (35, 10, -10)):
            img = MaskedImage(lab=lab, blobs=self.red().blobs)
            self.assertEqual(self.run_frames(img, 6), [])
        class NoisyImage(MaskedImage):
            def get_statistics(self, roi):
                return Stats((47, 65, 46), (10, 30, 30))
        self.assertEqual(self.run_frames(NoisyImage(blobs=self.red().blobs), 6), [])

    def test_partial_seed_must_be_consecutive_and_expires_without_evidence(self):
        self.run_frames(self.red(), 4)
        self.detector.update_tracking([], self.clock())
        self.clock.advance()
        self.assertEqual(self.run_frames(self.red(), 4), [])
        item = self.run_frames(self.red(), 1)[0]
        self.clock.advance(701)
        self.assertEqual(self.detector.update_tracking([], self.clock()), [])
        self.assertFalse(self.detector.tracker.has_partial_reference('RED', self.clock()))

    def test_confirmed_partial_has_keep_threshold_without_becoming_full_reference(self):
        before = self.run_frames(self.red())[0]
        # 颜色离固定中心更远但类别仍清楚，质量分处在0.75～0.80：只允许已有轨迹保持。
        class WeakImage(MaskedImage):
            def get_statistics(self, roi):
                self.calls.append(roi)
                return Stats((47, 69, 53), (3, 9, 9))
        weak = WeakImage(blobs=self.red().blobs)
        for _ in range(20):
            current = self.run_frames(weak, 1)[0]
            self.assertEqual(current['track_id'], before['track_id'])
            self.assertEqual(current['stable_state'], 'OCCLUDED')
            self.assertLess(current['confidence'], cfg.PARTIAL_SEED_MIN_CONFIDENCE)
            self.assertGreaterEqual(current['confidence'], cfg.PARTIAL_MIN_CONFIDENCE)
            self.assertFalse(current['full_center_known'])
            self.assertIsNone(current['last_full_observed_timestamp_ms'])
            self.assertFalse(current['eligible_for_selection'])
        with patch.object(self.Detector, '_init_camera'):
            cold = self.Detector()
        for i in range(6):
            self.assertEqual(cold.detect(weak, i * 60), [])

    def test_measured_bright_yellow_does_not_fall_below_seed_confidence(self):
        img = MaskedImage(lab=(87, -25, 85), blobs=[PartialBlob(133, 118, 41, 46, 919, solidity=.54)])
        before = self.run_frames(img)[0]
        self.assertEqual(before['color'], 'YELLOW')
        self.assertGreaterEqual(before['confidence'], cfg.PARTIAL_SEED_MIN_CONFIDENCE)
        after = self.run_frames(img, 40)[0]
        self.assertEqual(before['track_id'], after['track_id'])
        self.assertEqual(after['stable_state'], 'OCCLUDED')
        self.assertFalse(after['full_center_known'])

    def test_partial_seed_to_full_requires_recovery_same_id(self):
        before = self.run_frames(self.red())[0]
        # 完整红块上移，框只少量贴到屏蔽边缘，中心变化仍在关联门内。
        img = Image(lab=(47, 65, 46), blobs=[Blob(182, 115, 37, 37, 1100)])
        for expected in ('RECOVER', 'RECOVER', 'TRACK'):
            out = self.run_frames(img, 1)[0]
            self.assertEqual(out['track_id'], before['track_id'])
            self.assertEqual(out['stable_state'], expected)
        self.assertTrue(out['last_full_observed_timestamp_ms'] is not None)

    def test_visible_regions_do_not_overlap_any_mask_and_are_bounded(self):
        masks = ((140, 150, 82, 60), (0, 128, 145, 112), (275, 128, 125, 112))
        regions = unmasked_regions((100, 110, 220, 110), masks)
        self.assertLessEqual(len(regions), 8)
        for region in regions:
            for mask in masks:
                self.assertEqual(overlap_fraction(region, mask), 0)
        for i, first in enumerate(regions):
            for second in regions[i + 1:]:
                self.assertEqual(overlap_fraction(first, second), 0)

    def test_missing_freetype_draws_visible_text_without_native_glyph_images(self):
        class BitmapOSD(OSD):
            def draw_string_advanced(self, *args, **kwargs):
                raise RuntimeError('FreeType unavailable')
            def draw_image(self, *args, **kwargs):
                raise AssertionError('fallback must not depend on native glyph copies')
        self.detector.osd = BitmapOSD()
        image_module = self.Detector._draw_text.__globals__['image']
        with patch.object(image_module, 'Image', create=True,
                          side_effect=AssertionError('native font images unavailable')):
            self.detector._draw_text(0, 0, 18, 'RED OCCLUDED', (255, 0, 0))
            self.detector._draw_text(0, 20, 18, 'RED OCCLUDED', (255, 0, 0))
        self.assertTrue(self.detector._text_overlay_enabled)
        self.assertEqual(self.detector._text_backend, 'bitmap')
        self.assertGreater(len(self.detector.osd.rectangles), 0)
        for (x, y, width, height), style in self.detector.osd.rectangles:
            self.assertGreater(width * height, 0)
            self.assertEqual(style['color'], (255, 0, 0))
            self.assertTrue(style['fill'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
