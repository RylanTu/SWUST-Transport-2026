"""抓取通道与闭合路径测试；不连接硬件。"""
import unittest
import numpy as np
from dynamic_capture_lane import CaptureLane, closure_path_clear
from dynamic_pick_service import Geometry
from test_dynamic_pick_service import calibration


class LaneTests(unittest.TestCase):
    def make_scan(self):
        geometry,lane=self.make_lane()
        lane.scan=np.array([[60.,0.,170.],[60.,0.,180.],[60.,0.,190.]])
        return lane

    def test_visible_target_skips_initial_detour(self):
        lane=self.make_scan()
        self.assertIsNone(lane.step([40,0,180],1,[150,0]))
        self.assertEqual(lane.phase,'follow')

    def test_scan_advances_only_after_arrival_and_dwell(self):
        lane=self.make_scan()
        np.testing.assert_allclose(lane.step([40,0,180],1),[60,0,170])
        self.assertEqual(lane.phase,'scan')
        lane.step([60,0,170],2)
        np.testing.assert_allclose(lane.step([60,0,170],2.08),[60,0,170])
        np.testing.assert_allclose(lane.step([60,0,170],2.16),[60,0,180])
        # 移动过程中发现目标就交给Tracker，不等扫完整圈。
        self.assertIsNone(lane.step([60,0,175],2.2,[150,0]))

    def test_scan_cannot_interrupt_low_recovery(self):
        lane=self.make_scan();lane.recover('lost')
        np.testing.assert_allclose(lane.step([60,40,190],1,[150,0]),[60,0,190])
        self.assertEqual(lane.phase,'raise')

    def make_lane(self):
        geometry=Geometry(calibration())
        lane=CaptureLane(dict(validated=True,wait_pose=[60,10,170],safe_lift_mm=0,
            capture_xy_box=[[120,200],[-50,50]],loss_seconds=.16),geometry)
        return geometry,lane

    def test_raise_before_return_even_when_target_visible(self):
        _,lane=self.make_lane()
        np.testing.assert_allclose(lane.step([90,50,200],1,[150,0]),[90,0,200])
        self.assertEqual(lane.phase,'raise')
        np.testing.assert_allclose(lane.step([90,0,200],1.04),[60,0,170])
        self.assertEqual(lane.phase,'return')

    def test_feedback_confirms_wait_before_acquisition(self):
        _,lane=self.make_lane()
        np.testing.assert_allclose(lane.step([60,0,170],1,[150,0]),[60,10,170])
        self.assertEqual(lane.phase,'prepare')
        self.assertIsNone(lane.step([60,10,170],1.1,[150,0]))
        self.assertEqual(lane.phase,'follow')

    def test_left_exit_retracts_without_horizontal_sweep(self):
        _,lane=self.make_lane();lane.phase='follow';lane.last_seen=1
        np.testing.assert_allclose(lane.step([90,50,195],1.1,[170,60]),[90,0,195])
        self.assertEqual(lane.phase,'raise')

    def test_missing_target_timeout_returns(self):
        _,lane=self.make_lane();lane.phase='follow';lane.last_seen=1
        np.testing.assert_allclose(lane.step([90,50,195],1.1),[90,50,195])
        np.testing.assert_allclose(lane.step([90,50,195],1.2),[90,0,195])

    def test_known_exit_returns_to_entry_and_waits_without_scanning(self):
        lane=self.make_scan();lane.phase='follow';lane.last_seen=1
        np.testing.assert_allclose(lane.step([90,50,195],1.1,[170,60]),[90,0,195])
        self.assertTrue(lane.entry_wait)
        # 即使此时又看到离开的物块，也先完成抬升和返回，不能抢占回程。
        np.testing.assert_allclose(lane.step([90,0,195],1.2,[170,40]),[60,0,170])
        self.assertEqual(lane.phase,'return')
        np.testing.assert_allclose(lane.step([60,0,170],1.3),[60,10,170])
        for t in (1.4,2.,3.,5.):
            np.testing.assert_allclose(lane.step([60,10,170],t),[60,10,170])
            self.assertEqual(lane.phase,'wait')
        self.assertIsNone(lane.step([60,10,170],5.1,[150,-40]))
        self.assertEqual(lane.phase,'follow')
        self.assertFalse(lane.entry_wait)

    def test_initial_search_and_unknown_loss_still_scan(self):
        lane=self.make_scan();lane.recover('target lost')
        lane.step([60,0,170],1)
        self.assertEqual(lane.phase,'scan')
        self.assertFalse(lane.entry_wait)

    def test_predicted_joint_limit_also_returns_to_entry(self):
        lane=self.make_scan();lane.recover('inverse target outside joint box')
        lane.step([60,0,190],1)
        self.assertTrue(lane.entry_wait)
        self.assertEqual(lane.phase,'return')

    def test_unvalidated_config_rejected(self):
        with self.assertRaises(ValueError):CaptureLane({'validated':False},Geometry(calibration()))

    def test_closure_rejects_target_escaping_aperture(self):
        geometry,_=self.make_lane()
        class Target:
            def predict(self,t):return np.array([160.,t*200])
        self.assertFalse(closure_path_clear(geometry,np.array([60.,50.,180.]),
            np.array([60.,50.,180.]),Target(),0,.1,20,32,2))
        class Stationary:
            def predict(self,t):return np.array([160.,0])
        self.assertTrue(closure_path_clear(geometry,np.array([60.,50.,180.]),
            np.array([60.,50.,180.]),Stationary(),0,.1,20,32,2))


if __name__=='__main__':unittest.main()
