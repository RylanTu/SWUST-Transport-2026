import json,unittest
from unittest.mock import patch
from pathlib import Path
from functools import partial
import cv2,numpy as np
from recognition import color_mask
from material_circle_fast import contour_first_top,target_circles,textured_black_caps
class BlackTexture(unittest.TestCase):
    folder=Path(__file__).parent/'testdata/black_texture_20261114'
    def test_saved_reflective_caps(self):
        for label in json.loads((self.folder/'labels.json').read_text()):
            image=cv2.imread(str(self.folder/label['file']))
            rows=target_circles(image,'5',partial(contour_first_top,fast_search=True),color_mask,36)
            self.assertEqual(len(rows),1,label['file'])
            self.assertLess(np.linalg.norm(np.array([rows[0]['u'],rows[0]['v']])-label['center']),4,label['file'])
    def test_ambiguous_sidewall_and_clipped_top_are_rejected(self):
        for name in ['ambiguous-sidewall.png','clipped.png']:
            image=cv2.imread(str(self.folder/name))
            self.assertEqual(target_circles(image,'5',partial(contour_first_top,fast_search=True),color_mask,36),[],name)
    def test_black_miss_never_enters_slow_hough_recovery(self):
        with patch('recognition.material_top_circles',return_value=[]) as detector, \
             patch('material_circle_fast.underexposed_black_caps',return_value=[]), \
             patch('material_circle_fast.textured_black_caps',return_value=[]):
            self.assertEqual(contour_first_top(np.zeros((160,160,3),np.uint8),36,
                allow_black=True,target_color='5',fast_search=True),[])
            self.assertEqual(detector.call_count,1)
            self.assertEqual(detector.call_args[1]['candidate_mode'],'contour')

    def test_original_negative_caps_remain_rejected(self):
        for name in ['sidewall','clipped']:
            image=cv2.imread(str(self.folder.parent/'black_caps_20261113'/(name+'.png')))
            self.assertEqual(textured_black_caps(image,36),[])
if __name__=='__main__':unittest.main()
