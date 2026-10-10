"""Actual Jetson captures: dark/reflected black caps versus printed floor."""
import json
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
import recognition
from material_circle_fast import material_color_mask


class FieldMaterialTests(unittest.TestCase):
    folder = Path(__file__).resolve().parent / 'testdata/field_20261010'

    def detect(self, name):
        path = next(self.folder.glob('*'+name+'*.jpg'))
        config = json.loads((self.folder/'colors.json').read_text(encoding='utf-8'))
        with patch.object(recognition.COLOR_CALIBRATION, 'saved', config):
            return recognition.material_top_circles(cv2.imread(str(path)), None,
                                                    allow_black=True, hough_param2=15)

    def test_dark_and_reflected_black_remain_visible(self):
        for name in ('092834', '092854', '092918', '093118'):
            self.assertTrue(any(r['color']=='5' for r in self.detect(name)), name)
        row = next(r for r in self.detect('093118') if r['color']=='5')
        self.assertLess(np.hypot(row['u']-344, row['v']-182), 2)

    def test_digits_claw_shadow_and_white_hexagon_are_not_black_caps(self):
        for name in ('093915', '094007', '094941'):
            self.assertFalse(any(r['color']=='5' for r in self.detect(name)), name)

    def test_blue_cyan_yellow_are_not_relabelled_black(self):
        for name, code in (('093432','3'), ('093749','2'), ('093229','6')):
            rows = self.detect(name)
            self.assertTrue(any(r['color']==code for r in rows), name)
            self.assertFalse(any(r['color']=='5' for r in rows), name)

    def test_black_ignores_unstable_hue_but_keeps_brightness_limit(self):
        pixels = np.array([[[0,10,50], [90,10,50], [0,10,90]]], np.uint8)
        mask = material_color_mask(pixels, '5', [([29,0,0],[180,255,65])])
        self.assertEqual(mask.tolist(), [[255,255,0]])

    def test_auto_threshold_accepts_reflected_cap_and_rejects_saturated_blue(self):
        config = recognition.ColorCalibration()
        config.begin()
        config.sample('material','5',np.tile([30,12,90], (200,1)))
        bands = config.ranges('material',draft=True)['5']
        self.assertEqual(bands[1][1][1], 80)
        with self.assertRaises(recognition.RecognitionError):
            config.sample('material','5',np.tile([120,150,90], (200,1)))


if __name__ == '__main__':
    unittest.main()
