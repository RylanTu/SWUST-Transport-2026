"""闭爪连续短程追踪回归；没有硬件调用。"""
import unittest
from unittest.mock import Mock
import numpy as np
from dynamic_capture_lane import rolling_closure_path_clear
import test_continuous_arc as fixtures


class RollingTests(unittest.TestCase):
    def service(self):
        s=fixtures.ContinuousTests().service()
        s.settings['rolling_follow']=dict(validated=True,period_seconds=.04,axis_rates=[250,100,400])
        return s

    def test_midpoint_horizon_is_half_refresh_period(self):
        s=self.service();s.tracker=Mock()
        s.tracker.predict.return_value=np.array([160.,0.])
        s.intercept_xy(np.array([60.,50.,180.]),1.)
        self.assertAlmostEqual(s.tracker.predict.call_args[0][0],1+s.settings['command_latency_seconds']+.02)

    def test_full_close_endpoint_exceeds_packet_but_rolling_fits(self):
        s=self.service();pose=np.array([60.,50.,180.]);tracker=Mock()
        # 104.7mm/s是100mm半径、6秒一圈的切向速度。
        tracker.predict.side_effect=lambda t:np.array([160.,104.7*t])
        full=s.geometry.inverse(tracker.predict(.10),100,180)
        self.assertGreater(abs(full[2]-180),3)
        self.assertTrue(rolling_closure_path_clear(s.geometry,pose,tracker,0,.06,.04,20,32,2,[250,100,400]))

    def test_unreachable_or_slow_axis_rejects(self):
        s=self.service();pose=np.array([60.,50.,180.]);tracker=Mock()
        tracker.predict.side_effect=lambda t:np.array([160.,104.7*t])
        self.assertFalse(rolling_closure_path_clear(s.geometry,pose,tracker,0,.06,.04,20,32,2,[250,100,1]))
        tracker.predict.return_value=np.array([1000.,0.]);tracker.predict.side_effect=None
        self.assertFalse(rolling_closure_path_clear(s.geometry,pose,tracker,0,.06,.04,20,32,2,[250,100,400]))

    def test_invalid_cadence_rejected(self):
        s=self.service()
        for period in (0,float('nan'),.2):
            with self.assertRaises(ValueError):
                rolling_closure_path_clear(s.geometry,np.array([60.,50.,180.]),s.tracker,1.08,.06,period,20,32,2,[250,100,400])


if __name__=='__main__':unittest.main()
