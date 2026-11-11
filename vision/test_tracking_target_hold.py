"""实际直接下抓分支必须经过目标保持，避免反馈滞后导致反向抽动。"""
import unittest
import numpy as np
from test_indexed_stop_pick import controller


class TrackingHoldTests(unittest.TestCase):
    def test_far_target_catches_up_faster_without_near_gain_change(self):
        c=controller();q=np.array([80.,0.,180.])
        tool=c.g.tool(q)[:2,3]
        for distance, gain in ((8.,.35),(30.,.55),(50.,.55)):
            target=c.visual_goal(q,tool+[distance,0.],c.g.c['home_grip_z_mm'])
            actual=c.g.tool(target)[:2,3]
            expected=tool+np.array([gain*(distance-c.l.capture_error*.5),0.])
            np.testing.assert_allclose(actual,expected,atol=1e-6)

    def test_moving_target_reacquires_near_prediction_and_stops_predicting(self):
        c=controller(frame_age=.30);c.center_only=True;c.direct_grasp=True
        c.disk_center=np.array([240.,0.])
        q=np.array([80.,0.,180.]);material=dict(grasp_z_mm=115.)
        def point(angle):
            return c.disk_center+100*np.array([np.cos(angle),np.sin(angle)])
        c.step(q,1.,[point(np.pi)],1.1,material)
        c.step(q,1.1,[point(np.pi-.05)],1.2,material)
        self.assertEqual(c.tracking_omega,0.)  # 单次圆心跳动不足以开启前馈。
        c.step(q,1.2,[point(np.pi-.10)],1.3,material)
        self.assertLess(c.tracking_omega,0.)
        self.assertIsNotNone(c.step(q,1.3,[],1.4,material))
        current=point(np.pi-.20)
        c.step(q,1.4,[current],1.5,material)
        np.testing.assert_allclose(c.tracking_point,current)
        self.assertFalse(c.overview_pending)
        c.step(q,1.5,[current],1.6,material)
        self.assertEqual(c.tracking_omega,0.)
        np.testing.assert_allclose(c.predicted_tracking_point(1.7),current)

    def test_closing_uses_original_follow_step_limits(self):
        c=controller();c.center_only=True;c.direct_grasp=True;c.direct_grasp_z=115.
        q=np.array([80.,35.,180.]);c.last_tracking_goal=q+[4.,0.,2.]
        point=c.g.tool(q+[20.,0.,8.])[:2,3]
        c.filtered_point=point.copy()
        action,goal=c.direct_step(q,q,point,115.,True,False,point)
        self.assertEqual(action,1)
        np.testing.assert_allclose(goal,q+[4.,0.,2.])

    def test_saturated_push_does_not_bypass_yaw_filter(self):
        c=controller();c.center_only=True;c.direct_grasp=True
        q=np.array([190.,0.,180.])
        c.filtered_point=c.g.tool(np.array([210.,0.,180.]))[:2,3]
        noisy=c.g.tool(np.array([210.,0.,185.]))[:2,3]
        action,goal=c.direct_step(q,q,noisy,115.,False,False,noisy)
        self.assertEqual(action,1)
        self.assertGreater(c.requested_push_mm,q[0])
        np.testing.assert_allclose(goal,q)

    def test_at_depth_closes_without_waiting_for_center(self):
        c=controller(frame_age=.30);c.center_only=True;c.direct_grasp=True
        c.direct_grasp_z=115.
        q=np.array([80.,35.,180.])
        point=c.g.tool(q)[:2,3]+[10.,0.]
        c.filtered_point=point.copy()
        action,goal=c.direct_step(q,q,point,115.,False,False,point)
        self.assertEqual(action,2)
        np.testing.assert_allclose(goal,q)

    def test_recovery_sends_full_height_without_horizontal_motion(self):
        c=controller();c.direct_grasp=True;c.full_descent=True
        c.direct_grasp_z=112.
        q=np.array([80.,38.,180.])
        action,goal=c.retreat(q)
        self.assertEqual(action,5)
        np.testing.assert_allclose(goal,[80.,c.safe,180.])
        self.assertFalse(c.direct_descent_active)
        action,again=c.retreat(np.array([80.,20.,180.]))
        np.testing.assert_allclose(again,goal)

    def test_delayed_feedback_does_not_pull_back_either_axis(self):
        c=controller();q=np.array([80.,0.,180.])
        old=np.array([85.,0.,182.]);c.last_tracking_goal=old.copy()
        point=c.g.tool(np.array([90.,0.,184.]))[:2,3]
        target=np.array([82.,10.,181.])
        goal=c.tracking_goal(q,target,point)
        np.testing.assert_allclose(goal[[0,2]],old[[0,2]])
        self.assertGreater(goal[1],q[1])

    def test_real_target_reversal_is_not_suppressed(self):
        c=controller();q=np.array([80.,0.,180.])
        c.last_tracking_goal=np.array([85.,0.,182.])
        target=np.array([76.,0.,178.]);point=c.g.tool(target)[:2,3]
        goal=c.tracking_goal(q,target,point)
        self.assertLess(goal[0],q[0]);self.assertLess(goal[2],q[2])

    def test_small_noise_holds_yaw_and_push_without_blocking_lift(self):
        c=controller();q=np.array([80.,0.,180.]);c.last_tracking_goal=q.copy()
        target=q+np.array([.1,3,.02]);point=c.g.tool(target)[:2,3]
        goal=c.tracking_goal(q,target,point)
        np.testing.assert_allclose(goal[[0,2]],q[[0,2]])
        self.assertEqual(goal[1],3)

    def test_direct_branch_calls_shared_hold(self):
        c=controller();c.direct_grasp=True
        q=np.array([80.,0.,180.]);point=c.g.tool(q)[:2,3]+[10.,0.]
        c.filtered_point=point.copy();calls=[]
        original=c.tracking_goal
        def tracked(*args,**kwargs):
            calls.append(True);return original(*args,**kwargs)
        c.tracking_goal=tracked
        c.direct_step(q,q,point,100.,False,False)
        self.assertEqual(len(calls),1)

    def test_hold_cannot_bypass_low_height_step_limit(self):
        c=controller();q=np.array([80.,40.,180.])
        c.last_tracking_goal=np.array([90.,40.,184.])
        c.last_tracking_push=90.
        point=c.g.tool(np.array([95.,40.,185.]))[:2,3]
        goal=c.tracking_goal(q,q+[4.,0.,2.],point,hold_limits=(4.,2.))
        self.assertLessEqual(abs(goal[0]-q[0]),4.)
        self.assertLessEqual(abs(goal[2]-q[2]),2.)


if __name__=='__main__':unittest.main()
