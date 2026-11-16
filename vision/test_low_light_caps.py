"""保存图独立顶面标注：防止把更亮的背部侧壁作为黑块中心。"""
from pathlib import Path
import unittest
import cv2
import numpy as np
from recognition import material_top_circles


class LowLightCaps(unittest.TestCase):
    def image(self,name):
        return cv2.imread(str(Path(__file__).parent/'testdata/black_caps_20261113'/(name+'.png')))

    def test_complete_dark_tops(self):
        for name,expected in [('dim_top',(205.5,198.5)),('dark_top',(232.5,170.5))]:
            for fast in (False,True):
                rows=material_top_circles(self.image(name),36,True,target_color='5',fast_search=fast)
                self.assertEqual(len(rows),1)
                self.assertLess(np.hypot(rows[0]['u']-expected[0],rows[0]['v']-expected[1]),3)

    def test_sidewall_and_clipped_face_are_not_targets(self):
        for name in ('sidewall','clipped'):
            for fast in (False,True):
                self.assertEqual(material_top_circles(self.image(name),36,True,
                    target_color='5',fast_search=fast),[])


if __name__=='__main__':unittest.main()
