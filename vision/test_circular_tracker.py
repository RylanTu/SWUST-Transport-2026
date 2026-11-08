"""圆轨道预测只使用带时间戳的观测，测试不访问转盘或模拟器真值。"""
import unittest
import numpy as np
from dynamic_grasp import CircularTracker, Limits
from test_dynamic_pick_service import calibration


class CircularTests(unittest.TestCase):
    def make(self):
        return CircularTracker(Limits(**calibration()['limits']),dict(validated=True,center_xy_mm=[350,0],radius_mm=100))

    def test_curved_prediction_and_both_directions(self):
        for omega in (-1.,1.):
            tracker=self.make()
            for t in (1.,1.04,1.08):
                a=omega*(t-1)
                tracker.observe('1',t,[350+100*np.cos(a),100*np.sin(a)],t)
            point=tracker.predict(1.18)
            np.testing.assert_allclose(point,[350+100*np.cos(.18*omega),100*np.sin(.18*omega)],atol=1e-7)

    def test_stop_duplicate_and_stale_do_not_keep_turning(self):
        tracker=self.make()
        for t in (1.,1.04,1.08):
            tracker.observe('1',t,[350+100*np.cos(t),100*np.sin(t)],t)
        point=tracker.point.copy();count=tracker.count
        tracker.observe('1',1.08,point,1.08)
        self.assertEqual(tracker.count,count)
        for t in (1.12,1.16):tracker.observe('1',t,point,t)
        np.testing.assert_allclose(tracker.predict(1.2),point)
        with self.assertRaises(ValueError):tracker.predict(2)

    def test_calibration_required(self):
        with self.assertRaises(ValueError):CircularTracker(Limits(**calibration()['limits']),{'validated':False})


if __name__=='__main__':unittest.main()
