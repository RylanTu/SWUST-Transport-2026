"""Black caps photographed while the real task was waiting for colour 5."""
import json,math,unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import recognition
from material_circle_fast import target_circles
from material_center_calibration import candidate_region_is_full


class BlackReflectionSamples(unittest.TestCase):
    folder=Path(__file__).with_name('testdata')/'black_reflection_20261010'

    def test_reflected_cap_passes_the_formal_colour_and_region_checks(self):
        config=json.loads((self.folder/'colors.json').read_text())
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config):
            for filename in ('black-12.jpg','black-13.jpg','black-14.jpg'):
                with self.subTest(image=filename):
                    frame=cv2.imread(str(self.folder/filename))
                    rows=target_circles(frame,'5',recognition.material_top_circles,
                                       recognition.color_mask,36,None)
                    self.assertTrue(rows,filename)
                    row=max(rows,key=lambda candidate:candidate['quality'])
                    self.assertLess(math.hypot(row['u']-371,row['v']-200),6)
                    self.assertTrue(candidate_region_is_full(frame,row,'5',recognition.color_mask))


if __name__=='__main__':unittest.main()
