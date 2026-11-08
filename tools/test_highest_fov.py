"""最高位尺度与随动投影回归，仅离线。"""
import unittest
import numpy as np
import dynamic_image_loop_sim as sim
from study_highest_fov import anchored_config


class HighestFovTests(unittest.TestCase):
    def setUp(self):
        self.c=anchored_config(sim.simulation_config,77.30563049187968)
        self.g=sim.online.Geometry(self.c)

    def test_highest_depth_matches_photo(self):
        camera=self.g.camera([80,0,283.5])
        self.assertAlmostEqual(camera[2,3]-150,77.30563049187968)

    def test_descent_reduces_depth_not_intrinsics(self):
        high=self.g.camera([80,0,283.5]);low=self.g.camera([80,30.95,283.5])
        self.assertAlmostEqual(high[2,3]-low[2,3],30.95)
        self.assertAlmostEqual(low[2,3]-150,46.35563049187968)

    def test_ring_pixels_grow_on_descent(self):
        point=np.array([265.,0.,150.])
        high=np.linalg.inv(self.g.camera([80,0,283.5]))@np.r_[point,1]
        low=np.linalg.inv(self.g.camera([80,30.95,283.5]))@np.r_[point,1]
        self.assertGreater(self.g.k[0,0]*15/low[2],self.g.k[0,0]*15/high[2])

    def test_no_changes_to_production_material_height(self):
        self.assertEqual(sim.simulation_config()['materials']['1']['grasp_z_mm'],120)
        self.assertEqual(self.c['materials']['1']['grasp_z_mm'],120)


if __name__=='__main__':unittest.main()
