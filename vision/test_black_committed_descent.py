"""黑色下降提交后只依赖轴反馈与闭爪 ACK，不依赖后续相机。"""
import unittest
from unittest.mock import Mock, patch
import numpy as np
from dynamic_pick_service import DynamicPickService
from test_dynamic_pick_service import calibration, Port, decode

class BlackCommittedTests(unittest.TestCase):
    def service(self):
        c=calibration()
        c['materials']['5']=dict(c['materials']['1'])
        c['indexed_search']=dict(validated=True,overview_enabled=False,direct_grasp=True,
            centers_xy_mm=[[150,0],[220,60],[220,-60]])
        s=DynamicPickService(Mock(),Port(),c)
        with patch('dynamic_pick_service.LatestFrame'), patch('dynamic_pick_service.time.monotonic',return_value=10.):
            s.handle('#D,1,1,5,1000,50,0,180,0,0,7')
        s.port.sent.clear()
        s.telemetry_clock=Mock()
        s.telemetry_clock.update.side_effect=lambda tick,now:(now,'ok',0.)
        s.indexed.direct_grasp_z=112.
        s.indexed.tracking_stamp=9.
        s.indexed.tracking_point=None
        s.last_goal=np.array([50.,38.,180.])
        s.reader.snapshot.reset_mock()
        return s

    def test_missing_or_changed_image_cannot_interrupt_black_descent(self):
        s=self.service()
        s.reader.snapshot.side_effect=AssertionError('committed descent must not read camera')
        with patch('dynamic_pick_service.time.monotonic',return_value=10.1):
            s.handle('#D,1,2,5,1100,50,20,180,0,0,7')
        self.assertEqual(decode(s.port.sent[-1])[:6],(1,2,6,500,380,1800))
        self.assertFalse(s.indexed.recovering)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.2):
            s.handle('#D,1,3,5,1200,50,38,180,0,0,7')
        self.assertEqual(decode(s.port.sent[-1])[2],2)
        self.assertTrue(s.closing)
        self.assertFalse(s.close_accepted)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.21):
            s.handle('#A,1,3,ACCEPTED')
        with patch('dynamic_pick_service.time.monotonic',return_value=10.3):
            s.handle('#D,1,4,5,1300,50,38,180,0,0,7')
        self.assertEqual(decode(s.port.sent[-1])[2],4)
        s.reader.snapshot.assert_not_called()

    def test_skip_black_wins_before_descent_and_does_not_open_camera(self):
        c=calibration()
        c['materials']['5']=dict(c['materials']['1'])
        c['indexed_search']=dict(validated=True,skip_black_pick=True,
            centers_xy_mm=[[150,0],[220,60],[220,-60]])
        cameras=Mock()
        s=DynamicPickService(cameras,Port(),c)
        with patch('dynamic_pick_service.LatestFrame') as reader:
            s.handle('#D,1,1,5,1000,50,0,180,0,0,7')
            s.handle('#D,1,2,5,1040,50,0,180,0,0,7')
        self.assertEqual([decode(p)[2] for p in s.port.sent],[9,9])
        reader.assert_not_called()
        cameras.material.assert_not_called()

    def test_other_colors_and_uncommitted_black_still_require_vision(self):
        s=self.service()
        s.color='4'
        self.assertFalse(s.black_descent_committed())
        self.assertFalse(s.direct_close_from_feedback(1,2,np.array([50.,38.,180.]),10.1))
        s.color='5';s.indexed.direct_grasp_z=None
        self.assertFalse(s.black_descent_committed())
        self.assertFalse(s.direct_close_from_feedback(1,2,np.array([50.,38.,180.]),10.1))

if __name__=='__main__':unittest.main()
