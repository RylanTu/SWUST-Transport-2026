"""Manual black samples: annotated top centers, never the offset lower sidewall."""
from pathlib import Path
import unittest
import cv2
import numpy as np
from material_circle_fast import contour_first_top, underexposed_black_caps

class UnderexposedCaps(unittest.TestCase):
    def test_new_caps_keep_top_center(self):
        folder=Path(__file__).parent/'testdata/black_caps_20261114'
        for path in folder.glob('black-*.png'):
            expected=(253,130) if '22993dc' in path.name else (252,48)
            image=cv2.imread(str(path))
            for view,offset in [(image,(0,0)),(image[:,170:330],(170,0))]:
                rows=contour_first_top(view,36,allow_black=True,target_color='5',fast_search=True)
                self.assertEqual(len(rows),1,path.name)
                self.assertLess(np.hypot(rows[0]['u']+offset[0]-expected[0],
                                        rows[0]['v']+offset[1]-expected[1]),4,path.name)

    def test_old_negative_caps_and_cropped_new_cap(self):
        folder=Path(__file__).parent/'testdata'
        for name in ['sidewall','clipped']:
            image=cv2.imread(str(folder/'black_caps_20261113'/(name+'.png')))
            self.assertEqual(underexposed_black_caps(image,36),[])
        image=cv2.imread(str(folder/'black_caps_20261114'/'black-22993dc15c184e85ac5991a1c9e2a81b.png'))
        self.assertEqual(underexposed_black_caps(image[120:190,200:310],36),[])

    def test_existing_top_center_is_not_replaced_by_larger_circle(self):
        path=Path(__file__).parent/'testdata/black_caps_20261114/legacy_96.png'
        rows=contour_first_top(cv2.imread(str(path)),36,allow_black=True,target_color='5',fast_search=True)
        self.assertEqual(len(rows),1)
        self.assertLess(np.hypot(rows[0]['u']-251.5,rows[0]['v']-57.5),3)

    def test_colored_faces_are_not_black(self):
        for bgr in [(70,25,15),(15,50,20),(10,30,60),(60,55,20)]:
            image=np.full((180,180,3),180,np.uint8)
            cv2.circle(image,(90,90),45,bgr,-1)
            self.assertEqual(underexposed_black_caps(image,36),[])

if __name__=='__main__':unittest.main()
