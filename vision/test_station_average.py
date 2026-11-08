import unittest
from unittest.mock import Mock,patch
import numpy as np
import vision_targets as v
import station_ring as s
class AverageTests(unittest.TestCase):
    def test_five_fresh_centers_are_averaged_before_quantization(self):
        frame=np.zeros((480,640,3),np.uint8);capture=Mock()
        capture.read.return_value=(True,frame)
        rows=[dict(u=x,v=240.,line_angle_deg=0,circles=[(100,240,50),(320,240,50),(540,240,50)]) for x in (320.,321.,320.,322.,320.)]
        with patch.object(v,'station_view',return_value=frame),patch.object(v,'find_station_center',side_effect=rows),patch('held_station_profile.held_metric_packet',return_value='031602382A+0000') as packet:
            self.assertTrue(v.run_station_center(Mock(ring=Mock(return_value=capture)),Mock(),calibrated_camera={},calibrated_target=(320,240)))
            self.assertEqual(capture.read.call_count,5)
            self.assertAlmostEqual(packet.call_args.args[0][0],320.6)
    def test_fast_miss_defers_hough_but_full_search_remains(self):
        frame=np.zeros((480,640,3),np.uint8)
        with patch.object(s,'_threshold_ring_candidates',return_value=[]),patch.object(s.cv2,'HoughCircles',return_value=None) as hough:
            self.assertIsNone(s.find_station_center(frame,fast_only=True))
            hough.assert_not_called()
            self.assertIsNone(s.find_station_center(frame))
            self.assertTrue(hough.called)
if __name__=='__main__':unittest.main()
