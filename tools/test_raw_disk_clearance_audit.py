"""离线边界验证，不导入串口、相机或运动入口。"""
import unittest
from raw_disk_clearance_audit import all_phase_segment_clear, segment_radial_bounds


class ClearanceTests(unittest.TestCase):
    def test_endpoints_clear_but_segment_crosses_ring(self):
        self.assertFalse(all_phase_segment_clear((-200,0),(200,0),(0,0),100,55))

    def test_grasp_start_cannot_claim_all_phase_safe(self):
        self.assertFalse(all_phase_segment_clear((100,0),(170,0),(0,0),100,55))

    def test_outer_corridor(self):
        self.assertTrue(all_phase_segment_clear((170,-100),(170,100),(0,0),100,55))

    def test_inner_region_is_not_exit(self):
        self.assertTrue(all_phase_segment_clear((0,0),(20,0),(0,0),100,55))
        self.assertFalse(all_phase_segment_clear((20,0),(170,0),(0,0),100,55))

    def test_tangent_not_certified(self):
        self.assertFalse(all_phase_segment_clear((155,-100),(155,100),(0,0),100,55))

    def test_zero_segment_and_translated_center(self):
        self.assertEqual(segment_radial_bounds((245,0),(245,0),(242,0)),(3,3))

    def test_invalid_geometry(self):
        with self.assertRaises(ValueError):
            all_phase_segment_clear((float('nan'),0),(0,0),(0,0),100,55)


if __name__ == '__main__':
    unittest.main()
