"""Saved green caps must keep their top center, excluding offset sidewall and background."""
import json
from pathlib import Path
import unittest
from functools import partial
import cv2
import numpy as np
from recognition import color_mask
from material_circle_fast import contour_first_top,target_circles,green_top_caps

class GreenCaps(unittest.TestCase):
    folder=Path(__file__).parent/'testdata/green_caps_20261114'
    def test_annotated_top_centers_in_full_and_tracking_crop(self):
        for label in json.loads((self.folder/'labels.json').read_text()):
            image=cv2.imread(str(self.folder/label['file']))
            u,v=label['center'];left=max(0,u-80);top=max(0,v-80)
            for view,offset in [(image,(0,0)),(image[top:v+80,left:u+80],(left,top))]:
                rows=target_circles(view,'4',partial(contour_first_top,fast_search=True),color_mask,36)
                self.assertEqual(len(rows),1,label['file'])
                self.assertLess(np.hypot(rows[0]['u']+offset[0]-u,rows[0]['v']+offset[1]-v),3,label['file'])
    def test_clipped_target_and_background_are_rejected(self):
        image=cv2.imread(str(self.folder/'clipped.png'))
        self.assertEqual(target_circles(image,'4',partial(contour_first_top,fast_search=True),color_mask,36),[])
        self.assertEqual(green_top_caps(image[35:160,130:260],36),[])
    def test_legacy_green_does_not_lock_onto_floor_ring(self):
        image=cv2.imread(str(self.folder/'legacy-green.png'))
        rows=target_circles(image,'4',partial(contour_first_top,fast_search=True),color_mask,36)
        self.assertEqual(len(rows),1)
        self.assertLess(np.hypot(rows[0]['u']-180,rows[0]['v']-114),3)

    def test_other_colors_do_not_become_green_caps(self):
        for color in [(180,100,30),(20,30,180),(10,150,180),(12,12,12)]:
            image=np.full((180,180,3),180,np.uint8)
            cv2.circle(image,(90,90),36,color,-1)
            self.assertEqual(green_top_caps(image,36),[])

if __name__=='__main__':unittest.main()
