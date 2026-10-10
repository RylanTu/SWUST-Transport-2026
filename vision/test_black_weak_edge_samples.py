"""Weak top edges need a verified surrounding body, not a relaxed threshold alone."""
import json,math,unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import recognition
import material_circle_fast as fast
from material_center_calibration import candidate_region_is_full

class BlackWeakEdgeSamples(unittest.TestCase):
    folder=Path(__file__).with_name('testdata')/'black_weak_edge_20261011'

    def test_dim_top_not_the_larger_base_is_returned(self):
        config=json.loads((self.folder/'colors.json').read_text())
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config):
            for filename in ('black-12.jpg','black-13.jpg','black-14.jpg'):
                with self.subTest(image=filename):
                    frame=cv2.imread(str(self.folder/filename))
                    rows=fast.target_circles(frame,'5',recognition.material_top_circles,
                                             recognition.color_mask,36)
                    self.assertEqual(len(rows),1)
                    self.assertLess(math.hypot(rows[0]['u']-376,rows[0]['v']-254),2)
                    self.assertTrue(candidate_region_is_full(frame,rows[0],'5',recognition.color_mask))

    def test_weak_top_without_body_evidence_is_rejected(self):
        frame=cv2.imread(str(self.folder/'black-14.jpg'))
        config=json.loads((self.folder/'colors.json').read_text())
        original=fast.material_edge_candidates
        def without_body(*args,**kwargs):
            gray,circles,channels=original(*args,**kwargs)
            if circles is not None:
                circles=circles[:,circles[0,:,2]<=43.2,:]
            return gray,circles,channels
        with patch.object(recognition.COLOR_CALIBRATION,'saved',config),patch.object(fast,'material_edge_candidates',without_body):
            self.assertEqual(recognition.material_top_circles(frame,36,allow_black=True,hough_param2=15,target_color='5'),[])

if __name__=='__main__':unittest.main()
