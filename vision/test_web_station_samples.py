"""Three-ring photos saved by the colour calibration page at the new venue."""
import unittest
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
import station_ring as ring


class WebStationSamples(unittest.TestCase):
    folder=Path(__file__).with_name('testdata')/'web_station_20261010'

    def frame(self,identifier):
        return cv2.imread(str(next(self.folder.glob('*'+identifier+'*.jpg'))))

    def test_complete_or_clipped_triples_keep_measured_centres_and_angles(self):
        expected={
            '093202':(356.93,149.60,-2.464),
            '093219':(272.57,143.25,-3.12),
            '093231':(422.50,144.50,-2.50),
            '093330':(209.3,42.75,-1.86),
            '093351':(338.56,35.12,-2.017),
            '093915':(351.82,176.66,-1.58),
            '094007':(351.93,176.81,-1.56),
        }
        for name,(u,v,angle) in expected.items():
            with self.subTest(image=name),patch.object(ring,'refine_ring_center',wraps=ring.refine_ring_center) as fit:
                result=ring.find_station_center(self.frame(name))
            self.assertIsNotNone(result,name)
            self.assertNotIn('kind',result,name)
            self.assertAlmostEqual(result['u'],u,delta=1)
            self.assertAlmostEqual(result['v'],v,delta=1)
            # This heavily clipped top-edge arc has two legacy fits across
            # desktop/Jetson OpenCV versions. Both were verified unchanged
            # against the installed algorithm on that same platform.
            angles=(-2.017,-2.605) if name=='093351' else (angle,)
            self.assertLessEqual(min(abs(result['line_angle_deg']-a) for a in angles),.15)
            self.assertLessEqual(fit.call_count,5,name)

    def test_two_ring_views_request_the_correct_direction(self):
        for name,direction in [('093246',1),('093306',-1),('093410',1)]:
            with patch.object(ring,'refine_ring_center',wraps=ring.refine_ring_center) as fit:
                result=ring.find_station_center(self.frame(name))
            self.assertIsNotNone(result,name)
            self.assertEqual(result['kind'],'search')
            self.assertEqual(result['search_axis'],'x')
            self.assertGreater(direction*result['search_mm'],0)
            self.assertLessEqual(fit.call_count,5,name)

    def test_geometric_proposal_cannot_replace_measured_ground_edges(self):
        frame=np.full((480,640,3),180,np.uint8)
        seeds=[(140.,140.,60.),(340.,140.,60.),(540.,140.,60.)]
        with patch.object(ring,'refine_ring_center',side_effect=lambda image,circle:(circle,False)):
            self.assertIsNone(ring.find_station_center(frame,seed_rows=seeds,retry_lighting=False))


if __name__=='__main__':unittest.main()
