"""Dark caps bordering both bright floor and a darker cylinder body."""
import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import recognition
from material_circle_fast import target_circles
from material_center_calibration import candidate_region_is_full


class BlackMixedBackgroundSamples(unittest.TestCase):
    def test_black_survives_mixed_edge_polarity_and_neutral_hue_drift(self):
        folder = Path(__file__).with_name('testdata') / 'black_mixed_background_20261011'
        config = json.loads((folder / 'colors.json').read_text())
        with patch.object(recognition.COLOR_CALIBRATION, 'saved', config):
            for filename in ('black-12.jpg', 'black-13.jpg', 'black-14.jpg'):
                with self.subTest(image=filename):
                    frame = cv2.imread(str(folder / filename))
                    rows = target_circles(frame, '5', recognition.material_top_circles,
                                          recognition.color_mask, 36)
                    self.assertEqual(len(rows), 1)
                    self.assertLess(math.hypot(rows[0]['u'] - 358, rows[0]['v'] - 302), 2)
                    self.assertTrue(candidate_region_is_full(
                        frame, rows[0], '5', recognition.color_mask))


if __name__ == '__main__':
    unittest.main()
