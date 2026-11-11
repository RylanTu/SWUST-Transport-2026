"""快速路径的坐标和歧义回归；不访问硬件。"""
import unittest
import json
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
import material_circle_fast as fast
from dynamic_pick_service import Geometry, detect
from test_dynamic_pick_service import calibration


class DetectionSpeedTests(unittest.TestCase):
    def test_actual_red_top_under_brightness_changes(self):
        root = Path(__file__).resolve().parents[1]
        photo = root/'output/raw-pick-failure-20261110/static-gripper.png'
        config = root/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json'
        if not photo.exists() or not config.exists():
            self.skipTest('实车图像/标定文件未随测试环境提供')
        c = json.loads(config.read_text(encoding='utf8'))
        g = Geometry(c)
        original = cv2.imread(str(photo))
        centers = []
        for gain in (.7, .85, 1., 1.15):
            frame = np.clip(original.astype(float)*gain, 0, 255).astype(np.uint8)
            rows = detect(frame, g, [24.43, 0, 283.5], dict(c['materials']['1'], color='1'))
            self.assertEqual(len(rows), 1, gain)
            uv = g.project(np.r_[rows[0], 140], [24.43, 0, 283.5])
            # 实图人工检查的顶面区域；不是用算法自身输出作为真值。
            self.assertTrue(728 < uv[0] < 741 and 498 < uv[1] < 513, uv)
            centers.append(uv)
        self.assertLess(np.max(np.linalg.norm(np.array(centers)-centers[2], axis=1)), 1.)
        pose = [24.43, 0, 283.5]
        material = dict(c['materials']['1'], color='1')
        rows = detect(original, g, pose, material, stop_window=(np.array([142.62, 0]), 20.))
        self.assertEqual(len(rows), 1)
        cropped_center = g.project(np.r_[rows[0], material['top_z_mm']], pose)
        np.testing.assert_allclose(cropped_center, centers[2], atol=2.)
        self.assertEqual(detect(original, g, pose, material,
                                stop_window=(np.array([292.62, -86.6]), 20.)), [])

    def test_scaled_maps_preserve_pixel_centers_and_distortion(self):
        c = calibration()
        c['distortion'] = [-.08, .02, .001, -.002, 0]
        g = Geometry(c)
        yy, xx = np.mgrid[:480, :640]
        frame = np.dstack((xx/3, yy/2, (xx+yy)/5)).astype(np.uint8)
        full = g.undistort(frame)
        for scale in (.36416749, .6, 1.2):
            direct = g.undistort_scaled(frame, scale)
            reference = cv2.resize(full, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR)
            self.assertEqual(direct.shape, reference.shape)
            # 避开图像边界的两次插值差；线性渐变验证实际采样点，没有半像素漂移。
            np.testing.assert_allclose(direct[10:-10, 10:-10].astype(float),
                                       reference[10:-10, 10:-10], atol=2)
            maps = g._scaled_maps
            g.undistort_scaled(frame, scale)
            self.assertIs(maps, g._scaled_maps)

    def test_internal_glare_only_suppressed_inside_strong_same_color_rim(self):
        outer = dict(u=100, v=100, r=41, color='1', support=1., rim_contrast=.5, quality=.7)
        inner = dict(u=100, v=110, r=33, color='1', support=.87, rim_contrast=.01, quality=.72)
        self.assertTrue(fast._inside_strong_rim(inner, outer))
        self.assertFalse(fast._inside_strong_rim(dict(inner, u=170), outer))
        self.assertFalse(fast._inside_strong_rim(dict(inner, color='2'), outer))
        self.assertFalse(fast._inside_strong_rim(inner, dict(outer, support=.6)))

    def test_separate_weak_candidate_keeps_original_fallback(self):
        strong = dict(u=100, v=100, r=36, color='1', support=1., rim_contrast=.5, quality=1.)
        weak = dict(strong, u=220, support=.7, rim_contrast=0)
        with patch('recognition.material_top_circles', side_effect=[[], [strong, weak], [strong, weak]]) as detect:
            self.assertEqual(fast.contour_first_top(np.zeros((10,10,3), np.uint8), 36, target_color='1'), [strong, weak])
        self.assertEqual(detect.call_count, 3)

    def test_black_keeps_original_path(self):
        with patch('recognition.material_top_circles', side_effect=[[], []]) as detect:
            fast.contour_first_top(np.zeros((10,10,3), np.uint8), 36, target_color='5')
        self.assertEqual(detect.call_count, 2)


if __name__ == '__main__':
    unittest.main()
