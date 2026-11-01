import unittest
from station_motion_bridge import encode_delta


class StationMotionBridgeTests(unittest.TestCase):
    def test_reference_and_subpixel_units(self):
        reference=dict(u=924.05,v=530.79,line_angle_deg=-5.47)
        self.assertEqual(encode_delta(reference,reference),'+0000+0000+0000')
        result=dict(u=925.35,v=530.29,line_angle_deg=-4.80)
        self.assertEqual(encode_delta(result,reference),'+0013-0005+0067')

    def test_rotation_wrap_is_relative_to_camera_mount(self):
        a=dict(u=900,v=500,line_angle_deg=179.9)
        b=dict(u=900,v=500,line_angle_deg=-179.9)
        self.assertEqual(encode_delta(b,a),'+0000+0000+0020')

    def test_out_of_range_is_rejected_not_truncated(self):
        with self.assertRaises(ValueError):
            encode_delta(dict(u=3000,v=0,line_angle_deg=0),dict(u=0,v=0,line_angle_deg=0))


if __name__=='__main__':unittest.main()
