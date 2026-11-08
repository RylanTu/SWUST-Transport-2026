import unittest
from unittest.mock import Mock, patch
import numpy as np
import test_continuous_arc as fixtures
from dynamic_close_tracking import associate_closing_target
from test_dynamic_pick_service import decode


class CloseTrackingTests(unittest.TestCase):
    def setUp(self):
        self.s=fixtures.ContinuousTests().service()
        self.t=self.s.tracker

    def test_start_beyond_capture_error_is_associated(self):
        point=associate_closing_target(self.t,1.12,[[164,0]])
        np.testing.assert_allclose(point,[164,0])

    def test_sudden_stop_can_match_old_position(self):
        self.t.velocity=np.array([100.,0])
        np.testing.assert_allclose(associate_closing_target(self.t,1.12,[[160,0]]),[160,0])

    def test_old_missing_ambiguous_and_jump_rejected(self):
        for stamp,points in ((1.08,[[160,0]]),(1.12,[]),(1.12,[[160,0],[161,0]]),(1.12,[[500,0]]),(1.5,[[160,0]])):
            self.assertIsNone(associate_closing_target(self.t,stamp,points))
        self.assertEqual(self.t.stamp,1.08)

    def test_large_legal_goal_keeps_pursuing_bounded_step(self):
        s=self.s;s.reader=Mock();s.reader.snapshot.return_value=None
        s.history=Mock();s.close_sent_at=1.08;s.close_grasp_z=100
        s.intercept_xy=Mock(return_value=np.array([180.,0.]))
        with patch('dynamic_pick_service.time.monotonic',return_value=1.12):
            s.closing_follow(1,5,np.array([60.,50.,180.]),1.12)
        packet=decode(s.port.sent[-1]);self.assertEqual(packet[2],1)
        self.assertTrue(s.last_decision['bounded_step'])
        self.assertLessEqual(abs(s.last_goal[0]-60),8)
        self.assertGreater(s.last_goal[0],60)

    def test_new_frame_updates_tracker_in_closing_service(self):
        s=self.s;s.history=Mock();s.history.at.return_value=dict(push_mm=60,lift_mm=50,yaw_deg=180)
        s.reader=Mock();s.reader.snapshot.return_value=(1.12,np.zeros((10,10,3)))
        s.backend=Mock();s.backend.detect.return_value=[np.array([164.,0.])]
        s.last_frame=1.08;s.close_sent_at=1.08;s.close_grasp_z=100
        with patch('dynamic_pick_service.time.monotonic',return_value=1.12):
            s.closing_follow(1,5,np.array([60.,50.,180.]),1.12)
        self.assertEqual(s.tracker.stamp,1.12)
        np.testing.assert_allclose(s.tracker.point,[164,0])

    def completion_fixture(self, point=(160.,0.), stamp=1.20):
        s=self.s
        s.close_confirmation=True;s.close_accepted=True
        s.close_sent_at=1.08;s.close_accepted_at=1.08;s.close_grasp_z=100;s.last_frame=1.08
        s.history=Mock();s.history.at.return_value=dict(push_mm=60,lift_mm=50,yaw_deg=180)
        s.reader=Mock();s.reader.snapshot.return_value=(stamp,np.zeros((10,10,3)))
        s.backend=Mock();s.backend.detect.return_value=[np.array(point)]
        return s

    def test_v4_fresh_aligned_frame_completes_after_close(self):
        s=self.completion_fixture()
        with patch('dynamic_pick_service.time.monotonic',return_value=1.20):
            s.closing_follow(1,6,np.array([60.,50.,180.]),1.20)
        self.assertEqual(decode(s.port.sent[-1])[2],4)

    def test_v4_offset_keeps_following_after_old_deadline(self):
        s=self.completion_fixture((164.,0.))
        with patch('dynamic_pick_service.time.monotonic',return_value=1.20):
            s.closing_follow(1,6,np.array([60.,50.,180.]),1.20)
        self.assertEqual(decode(s.port.sent[-1])[2],1)

    def test_v4_duplicate_frame_does_not_confirm(self):
        s=self.completion_fixture();s.last_frame=1.20
        s.tracker.observe('1',1.20,[160.,0.],1.20)
        with patch('dynamic_pick_service.time.monotonic',return_value=1.20):
            s.closing_follow(1,6,np.array([60.,50.,180.]),1.20)
        self.assertEqual(decode(s.port.sent[-1])[2],1)

    def test_v4_missing_ack_or_preclose_exposure_cannot_confirm(self):
        for stamp,ack in ((1.12,True),(1.20,False)):
            s=self.completion_fixture(stamp=stamp);s.close_accepted=ack
            with patch('dynamic_pick_service.time.monotonic',return_value=1.20):
                s.closing_follow(1,6,np.array([60.,50.,180.]),1.20)
            self.assertEqual(decode(s.port.sent[-1])[2],1)

    def test_late_ack_delays_visual_completion(self):
        s=self.completion_fixture();s.close_accepted_at=1.18
        with patch('dynamic_pick_service.time.monotonic',return_value=1.20):
            s.closing_follow(1,6,np.array([60.,50.,180.]),1.20)
        self.assertEqual(decode(s.port.sent[-1])[2],1)

    def test_v4_poll_keeps_live_following_beyond_old_timeout(self):
        s=self.completion_fixture();s.closing=True;s.last_command=2.;s.started_at=1.
        s.cancel=Mock()
        with patch('dynamic_pick_service.time.monotonic',return_value=2.):s.poll()
        s.cancel.assert_not_called()
        with patch('dynamic_pick_service.time.monotonic',return_value=2.6):s.poll()
        s.cancel.assert_called_once()


if __name__=='__main__':unittest.main()
