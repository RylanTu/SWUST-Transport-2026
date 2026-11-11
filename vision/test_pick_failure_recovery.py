"""假串口/相机回归：打开失败不崩溃，计算耗时不冒充通信空闲。"""
import unittest
from unittest.mock import Mock,patch
from dynamic_pick_service import DynamicPickService
from dynamic_grasp import Limits
from recognition import RecognitionError
from test_dynamic_pick_service import calibration,Port,decode

class RecoveryTests(unittest.TestCase):
    def test_camera_failure_does_not_leave_half_session(self):
        cameras=Mock();cameras.material.side_effect=RecognitionError('CAMERA ERROR')
        s=DynamicPickService(cameras,Port(),calibration())
        for seq in (1,2):
            with self.assertRaises(RecognitionError):
                s.handle('#D,1,%d,1,1000,40,0,180,0,0,2'%seq)
            self.assertIsNone(s.session)
            self.assertIsNone(s.reader)
        self.assertEqual(cameras.material.call_count,2)

    def service(self):
        s=DynamicPickService(None,Port(),calibration())
        s.reader=Mock();s.session=1;s.last_sequence=2;s.closing=False
        s.limits=Limits(**calibration()['limits']);s.started_at=9
        s.last_command=10;s.last_dispatch_finished=10.6
        return s

    def test_slow_compute_then_immediate_poll_keeps_session(self):
        s=self.service()
        with patch('dynamic_pick_service.time.monotonic',return_value=10.601):s.poll()
        self.assertEqual(s.session,1)
        self.assertEqual(s.port.sent,[])

    def test_real_idle_still_cancels(self):
        s=self.service()
        with patch('dynamic_pick_service.time.monotonic',return_value=11.101):s.poll()
        self.assertIsNone(s.session)
        self.assertEqual(decode(s.port.sent[-1])[2],3)

    def test_compute_does_not_extend_total_deadline(self):
        s=self.service();s.started_at=-10
        with patch('dynamic_pick_service.time.monotonic',return_value=10.601):s.poll()
        self.assertIsNone(s.session)
