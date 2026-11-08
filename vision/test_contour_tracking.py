"""候选替换与反馈外推对照；不连接硬件。"""
import unittest
import cv2
import numpy as np
from unittest.mock import patch
from test_dynamic_pick_service import decode
from material_circle_fast import contour_first_top
import test_continuous_arc as fixtures


class ContourTests(unittest.TestCase):
    def test_low_retreat_does_not_reissue_old_horizontal_feedback(self):
        s=fixtures.ContinuousTests().service();s.settings['pipelined_descent']=True
        s.tracker.reset()
        for t in (1.,1.04,1.08):s.tracker.observe('1',t,[200.,0],t)
        s.last_goal=np.array([70.,54.,180.])
        with patch('dynamic_pick_service.time.monotonic',return_value=1.08):
            s.command(1,4,np.array([60.,50.,180.]),1.08,1.08)
        reply=decode(s.port.sent[-1])
        self.assertEqual(reply[3],700)
        self.assertLess(reply[4],500)
        self.assertNotEqual(reply[2],2)
    def test_delayed_lift_feedback_advances_plan_but_bounds_lead(self):
        s=fixtures.ContinuousTests().service();s.settings['pipelined_descent']=True
        pose=np.array([60.,0.,180.]);s.last_goal=np.array([60.,4.,180.])
        with patch('dynamic_pick_service.time.monotonic',return_value=1.08):
            s.command(1,4,pose,1.08,1.08)
        self.assertEqual(decode(s.port.sent[-1])[4],80)  # 旧逻辑重复发4mm，新逻辑8mm。
        s.last_pose=None;s.last_goal=np.array([60.,20.,180.])
        with patch('dynamic_pick_service.time.monotonic',return_value=1.08):
            s.command(1,5,pose,1.08,1.08)
        self.assertEqual(decode(s.port.sent[-1])[4],100)  # 冻结反馈不能积累无限超前。
    def test_complete_top_and_non_circle(self):
        image=np.full((220,220,3),180,np.uint8)
        cv2.circle(image,(110,110),36,(0,0,220),-1)
        rows=contour_first_top(image,36,target_color='1')
        self.assertTrue(rows)
        self.assertLess(min(np.hypot(r['u']-110,r['v']-110) for r in rows),1)
        image[:]=180;cv2.rectangle(image,(70,70),(150,150),(0,0,220),-1)
        self.assertFalse(contour_first_top(image,36,target_color='1'))

    def test_reached_goal_does_not_extrapolate_old_velocity(self):
        s=fixtures.ContinuousTests().service();s.settings['bounded_tool_prediction']=True
        s.last_goal=np.array([60.,50.,180.])
        tool=s.geometry.tool(s.last_goal)[:3,3]
        np.testing.assert_allclose(s.estimate_tool_xy(tool,np.array([100.,0]),.024),tool[:2])
        s.last_goal=np.array([61.,50.,180.])
        np.testing.assert_allclose(s.estimate_tool_xy(tool,np.array([100.,0]),.024),tool[:2]+[1,0])
        np.testing.assert_allclose(s.estimate_tool_xy(tool,np.array([-100.,0]),.024),tool[:2])


if __name__=='__main__':unittest.main()
