"""固定近车侧保底：实际控制入口回归，不连接设备。"""
import unittest
import numpy as np
from indexed_stop_pick import IndexedStopPick
from test_indexed_stop_pick import controller


def fixed():
    base=controller(True)
    x=IndexedStopPick(dict(validated=True,centers_xy_mm=base.centers.tolist(),
        fixed_near_pick=True,direct_grasp=True,center_only=True,
        require_stopped_grasp=False,cadence={'enabled':False}),base.g,base.l)
    x.full_travel=x.full_descent=True
    return x


class FixedNearTests(unittest.TestCase):
    def test_forced_stop_and_no_overview_or_far_slot_search(self):
        x=fixed();q=x.fixed_near_pose.copy()
        self.assertTrue(x.require_stopped_grasp)
        self.assertFalse(x.overview_pending)
        self.assertFalse(x.cadence.enabled)
        for i in range(500):
            stamp=1+i*.05
            a,q=x.step(q,stamp,[x.centers[1]],stamp,dict(grasp_z_mm=100))
            self.assertEqual(a,1)
            np.testing.assert_allclose(q,x.fixed_near_pose)
        self.assertEqual(x.index,0)
        self.assertFalse(x.direct_descent_active)

    def test_passing_target_does_not_pull_arm_or_descend(self):
        x=fixed();q=x.fixed_near_pose.copy()
        for i in range(15):
            stamp=1+i*.05
            p=x.fixed_near_center+[0,-14+i*2]
            a,goal=x.step(q,stamp,[p],stamp,dict(grasp_z_mm=100))
            self.assertEqual(a,1)
            np.testing.assert_allclose(goal,q)
            self.assertFalse(x.direct_descent_active)

    def test_stopped_target_aligns_then_closes_only_with_fresh_evidence(self):
        x=fixed();q=x.fixed_near_pose.copy();p=x.fixed_near_center+[3.,2.]
        seen_close=False
        for i in range(100):
            stamp=1+i*.05
            a,q=x.step(q,stamp,[p],stamp,dict(grasp_z_mm=100))
            self.assertNotEqual(a,6)  # 保底不下发整段下降。
            if i<4:self.assertAlmostEqual(q[1],x.safe)
            if a==2:
                self.assertTrue(x.target_is_stopped(stamp));seen_close=True;break
        self.assertTrue(seen_close)

    def test_motion_or_missing_target_aborts_descent(self):
        for condition in ('moving','missing','stale'):
            x=fixed();q=x.fixed_near_pose.copy();p=x.fixed_near_center.copy()
            for i in range(5):
                t=1+i*.05
                a,q=x.step(q,t,[p],t,dict(grasp_z_mm=100))
            self.assertTrue(x.direct_descent_active)
            points=[] if condition=='missing' else [p+[0,4]] if condition=='moving' else [p]
            a,goal=x.step(q,1.25,points,1.6 if condition=='stale' else 1.25,dict(grasp_z_mm=100))
            self.assertEqual(a,5);self.assertFalse(x.direct_descent_active)
            np.testing.assert_allclose(goal[[0,2]],q[[0,2]])
            self.assertLess(goal[1],q[1])

    def test_duplicate_frames_cannot_start_descent(self):
        x=fixed();q=x.fixed_near_pose.copy();p=x.fixed_near_center.copy()
        for _ in range(20):x.step(q,1.,[p],1.,dict(grasp_z_mm=100))
        self.assertEqual(len(x.samples),1)
        self.assertFalse(x.direct_descent_active)

    def test_low_start_raises_before_horizontal_move(self):
        x=fixed();q=x.fixed_near_pose+[10.,30.,5.]
        a,goal=x.step(q,1.,[],1.,dict(grasp_z_mm=100))
        self.assertEqual(a,5)
        np.testing.assert_allclose(goal[[0,2]],q[[0,2]])

    def test_service_missing_frame_holds_then_raises_without_advancing(self):
        from dynamic_pick_service import DynamicPickService
        from test_dynamic_pick_service import Port,decode
        x=fixed();q=x.fixed_near_pose.copy();p=x.fixed_near_center.copy()
        for i in range(5):
            t=1+i*.05
            a,q=x.step(q,t,[p],t,dict(grasp_z_mm=100))
        s=DynamicPickService(None,Port());s.indexed=x;s.limits=x.l
        s.indexed_pose=q;s.closing=False
        s.advance_indexed_descent(1,1,1.23)
        self.assertEqual(decode(s.port.sent[-1])[2],1)
        np.testing.assert_allclose(s.last_goal,q)
        s.advance_indexed_descent(1,2,1.5)
        self.assertEqual(decode(s.port.sent[-1])[2],5)
        self.assertFalse(x.direct_descent_active)


if __name__=='__main__':unittest.main()
