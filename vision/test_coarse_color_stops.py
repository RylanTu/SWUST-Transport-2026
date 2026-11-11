import unittest
from unittest.mock import patch
import numpy as np
from dynamic_pick_service import coarse_color_stops

class GeometryStub:
    c={'image_size':[320,240]}
    k=np.eye(3)
    distortion=np.zeros(5)
    def plane_point(self,p,pose,z):return np.r_[p,z]

class CoarseTests(unittest.TestCase):
    def test_two_colors_infer_only_remaining_search_stop(self):
        centers=np.array([[30,50],[160,50],[290,50]])
        def mask(hsv,color):
            out=np.zeros((240,320),np.uint8)
            if color=='1':out[40:60,20:40]=255
            if color=='2':out[40:60,150:170]=255
            return out
        materials={c:dict(top_z_mm=140) for c in ('1','2','5')}
        with patch('recognition.color_mask',side_effect=mask):
            r=coarse_color_stops(np.zeros((240,320,3),np.uint8),GeometryStub(),[0,0,0],materials,centers)
        np.testing.assert_allclose(r['5'],[centers[2]])
        with patch('recognition.color_mask',return_value=np.zeros((240,320),np.uint8)):
            r=coarse_color_stops(np.zeros((240,320,3),np.uint8),GeometryStub(),[0,0,0],materials,centers)
        self.assertEqual(r['5'],[])
