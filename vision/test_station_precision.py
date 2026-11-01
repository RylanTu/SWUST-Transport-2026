import unittest
import math
import cv2
import numpy as np
from station_precision import locate


class StationPrecisionTests(unittest.TestCase):
    @staticmethod
    def scene(angle=0, missing=False):
        im = np.full((1080, 1920, 3), 215, np.uint8)
        points = [(950+i*370*math.cos(math.radians(angle)),
                   540+i*370*math.sin(math.radians(angle))) for i in (-1, 0, 1)]
        for index, point in enumerate(points):
            if missing and index == 2:
                continue
            for radius in (60, 76, 90):
                cv2.circle(im, tuple(round(v) for v in point), radius, (35, 35, 35), 3,
                           cv2.LINE_AA)
        return im, points

    def test_native_centers_and_fixed_camera_roll(self):
        for angle in (-8, 0, 8):
            im, truth = self.scene(angle)
            r = locate(im)
            self.assertIsNotNone(r)
            self.assertFalse(r['calibrated_mm'])
            for fitted, expected in zip(r['circles'], truth):
                self.assertLess(math.dist(fitted[:2], expected), 1.0)
            self.assertAlmostEqual(r['line_angle_deg'], angle, delta=.15)

    def test_missing_ring_never_becomes_triplet(self):
        im, _ = self.scene(missing=True)
        self.assertIsNone(locate(im))

    def test_stale_seeds_do_not_supply_missing_pixels(self):
        im, _ = self.scene()
        r = locate(im)
        blank = np.full_like(im, 215)
        self.assertIsNone(locate(blank, r['search_circles']))

    def test_preview_cannot_be_mistaken_for_native(self):
        with self.assertRaises(ValueError):
            locate(np.zeros((480, 640, 3), np.uint8))


if __name__ == '__main__':
    unittest.main()
