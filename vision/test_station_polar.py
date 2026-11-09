"""极坐标局部细化的证据边界；不访问设备。"""
import unittest
import cv2
import numpy as np
from station_ring_polar import polar_center


class PolarTests(unittest.TestCase):
    def test_blank_image_is_not_evidence(self):
        _, accepted = polar_center(np.full((240,320),210,np.uint8),(160,120,45))
        self.assertFalse(accepted)

    def test_offset_seed_recovers_visible_rings(self):
        image = np.full((240,320,3),210,np.uint8)
        for radius in (35,45,55):
            cv2.circle(image,(160,120),radius,(20,20,20),2)
        point, accepted = polar_center(image,(163,118,45))
        self.assertTrue(accepted)
        self.assertLess(np.linalg.norm(np.array(point[:2])-[160,120]),2)
        self.assertEqual(point[2],45)
        # 灰度与彩色通路应给出相同结果。
        gray, valid = polar_center(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),(163,118,45))
        self.assertTrue(valid)
        np.testing.assert_allclose(gray,point)
