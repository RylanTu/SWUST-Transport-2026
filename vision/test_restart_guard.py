"""停顿末端闭爪窗口回归：不访问设备或模拟器真值。"""
import unittest
from unittest.mock import patch
import numpy as np
from dynamic_grasp import Tracker, Limits
import test_continuous_arc as fixtures
from test_dynamic_pick_service import calibration, decode


class RestartGuardTests(unittest.TestCase):
    def make(self):
        return Tracker(Limits(**calibration()['limits']))

    def test_unknown_initial_dwell_cannot_claim_time_remaining(self):
        t=self.make()
        for stamp in (1.,1.04,1.08):t.observe('1',stamp,[160,0],stamp)
        self.assertTrue(t.stopped)
        self.assertFalse(t.closure_window_safe(1.2,.8))

    def test_observed_stop_uses_exposure_interval_not_receive_time(self):
        t=self.make()
        for stamp,x in ((1.,150),(1.04,154),(1.08,158),(1.12,158),(1.16,158)):
            t.observe('1',stamp,[x,0],stamp+.06)
        self.assertAlmostEqual(t.stop_earliest,1.04)
        self.assertTrue(t.closure_window_safe(1.3,.8))
        # 保持静止到下限附近，重复帧不能把停顿起点往后挪。
        for stamp in np.arange(1.20,1.81,.04):t.observe('1',stamp,[158,0],stamp+.06)
        t.observe('1',t.stamp,[158,0],t.stamp+.06)
        self.assertFalse(t.closure_window_safe(1.85,.8))
        self.assertAlmostEqual(t.stop_earliest,1.04)

    def test_restart_and_identity_reset(self):
        t=self.make()
        for stamp in (1.,1.04,1.08):t.observe('1',stamp,[160,0],stamp)
        t.observe('1',1.12,[172,0],1.12)
        self.assertFalse(t.closure_window_safe(1.22,.8))
        t.observe('1',1.16,[184,0],1.16)
        self.assertTrue(t.closure_window_safe(1.22,.8))
        t.observe('2',1.20,[184,0],1.20)
        self.assertFalse(t.closure_window_safe(1.22,.8))

    def test_stop_jitter_cannot_extend_dwell_deadline(self):
        t=self.make()
        for stamp,x in ((1.,150),(1.04,154),(1.08,158),(1.12,158),(1.16,158)):
            t.observe('1',stamp,[x,0],stamp)
        earliest=t.stop_earliest
        for stamp,x in ((1.20,161),(1.24,158),(1.28,158),(1.32,158)):
            t.observe('1',stamp,[x,0],stamp)
        self.assertEqual(t.stop_earliest,earliest)

    def test_old_command_closes_but_guard_keeps_following(self):
        for enabled in (False,True):
            s=fixtures.ContinuousTests().service()
            if enabled:
                s.settings['rolling_follow']=dict(validated=True,period_seconds=.04,
                    axis_rates=[250,100,400],minimum_dwell_seconds=.8)
            with patch('dynamic_pick_service.time.monotonic',return_value=1.08):
                s.command(1,4,np.array([60.,50.,180.]),1.08,1.08)
            self.assertEqual(decode(s.port.sent[-1])[2],1 if enabled else 2)
            if enabled:self.assertEqual(s.last_decision['rejection'],'restart_window')


if __name__=='__main__':unittest.main()
