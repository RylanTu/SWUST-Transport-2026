import unittest
import numpy as np
from scene_rasterizer import Rasterizer


class RasterTests(unittest.TestCase):
    def setUp(self):
        self.r=Rasterizer(np.array([[50.,0,32],[0,50,24],[0,0,1]]),np.zeros(5),(64,48))

    def test_depth_independent_of_submission_order(self):
        back=np.array([[-1,-1,3],[1,-1,3],[1,1,3],[-1,1,3.]])
        front=back.copy();front[:,2]=2
        faces=[(back,(0,0,255)),(front,(0,255,0))]
        a=self.r.render(faces);b=self.r.render(list(reversed(faces)))
        np.testing.assert_array_equal(a,b)
        np.testing.assert_array_equal(a[24,32],[0,255,0])

    def test_far_offscreen_face_cannot_fold_into_view(self):
        points=np.array([[100,100,2],[101,100,2],[101,101,2.]])
        self.assertTrue(np.all(self.r.render([(points,(0,0,255))])==164))


if __name__=='__main__':unittest.main()
