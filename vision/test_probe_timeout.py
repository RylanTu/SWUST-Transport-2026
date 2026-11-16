"""An expired inference cannot freeze a high-position probe or manufacture a fresh target."""
import unittest
from unittest.mock import Mock,patch
from test_indexed_stop_pick import controller
from dynamic_pick_service import DynamicPickService,packet

class ProbeTimeout(unittest.TestCase):
    def fixture(self):
        x=controller(True);x.center_only=x.direct_grasp=True
        q=x.overview_pose.copy();q[1]=x.safe
        x.center_probe_goal=q.copy();x.center_probe_deadline=2.
        x.overview_pending=False;x.phase='center_probe';x.center_probes=[x.centers[0].copy()]
        return x,q
    def test_expiry_preserves_search_history_without_target_evidence(self):
        x,q=self.fixture()
        self.assertFalse(x.expire_probe_without_frame(1.9,q))
        self.assertTrue(x.expire_probe_without_frame(2.1,q))
        self.assertTrue(x.overview_pending)
        self.assertIsNone(x.center_probe_goal)
        self.assertIsNone(x.tracking_point)
        self.assertEqual(len(x.center_probes),1)
        self.assertFalse(x.expire_probe_without_frame(3.,q))
    def test_low_or_closing_pose_does_not_switch_search(self):
        x,q=self.fixture();self.assertFalse(x.expire_probe_without_frame(3.,q,closing=True))
        q[1]=x.safe+2;self.assertFalse(x.expire_probe_without_frame(3.,q))
        self.assertIsNotNone(x.center_probe_goal)
    def test_service_clears_cached_motion_without_sending_motion(self):
        x,q=self.fixture();service=DynamicPickService.__new__(DynamicPickService)
        service.indexed=x;service.closing=False;service.port=Mock()
        service.indexed_handoff_goal=q.copy();service.indexed_handoff_deadline=4.
        service.last_goal=q.copy();service.indexed_goal_stamp=1.
        service.switch_indexed_exposure=Mock()
        self.assertTrue(service.expire_indexed_probe(3.,q))
        self.assertIsNone(service.indexed_handoff_goal)
        self.assertIsNone(service.last_goal)
        service.switch_indexed_exposure.assert_called_once_with(True)
        service.port.write.assert_not_called()

    def test_hold_expires_probe_when_no_usable_frame_arrives(self):
        x,q=self.fixture();service=DynamicPickService.__new__(DynamicPickService)
        service.indexed=x;service.indexed_pose=q;service.closing=False
        service.port=Mock();service.switch_indexed_exposure=Mock()
        service.keep_indexed_handoff=Mock(return_value=False);service.limits=x.l
        service.indexed_handoff_goal=q.copy();service.indexed_handoff_deadline=4.
        with patch('dynamic_pick_service.time.monotonic',return_value=3.):service.hold(1,2)
        self.assertTrue(x.overview_pending)
        self.assertIsNone(x.center_probe_deadline)
        service.port.write.assert_called_once_with(packet(1,2,0))

if __name__=='__main__':unittest.main()
