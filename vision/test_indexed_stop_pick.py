"""三停位策略离线测试：不连接相机、串口或网络。"""
import unittest
import numpy as np
from indexed_stop_pick import IndexedStopPick
from dynamic_pick_service import Geometry
from dynamic_grasp import Limits,pixel_to_base
from test_dynamic_pick_service import calibration


def controller(overview=False):
    c=calibration()
    c['validated_joint_box']=[[1,190],[0,135],[130,230]]
    g=Geometry(c)
    points=[[150,0],[220,60],[220,-60]]
    return IndexedStopPick(dict(validated=True,centers_xy_mm=points,overview_enabled=overview),g,Limits(**c['limits']))


class IndexedTests(unittest.TestCase):
    def test_restart_goes_directly_next_and_ignores_old_target(self):
        x=controller();q=np.array([50.,0.,180.]);x.locked=0;x.anchor=np.array([150.,0.])
        a,q=x.step(q,1,[[154,0]],1,dict(grasp_z_mm=100))
        self.assertEqual(a,1);self.assertEqual(x.next_stop,1)
        for n in range(1,40):
            a,q=x.step(q,1+n*.04,[[154,0]],1+n*.04,dict(grasp_z_mm=100))
        self.assertEqual(x.phase,'wait_next_stop')
        self.assertEqual(x.next_stop,1)
        np.testing.assert_allclose(q,x.observers[1],atol=1)
        # 相同颜色到下一停位后仍重新积累停稳证据。
        a,q=x.step(q,2.6,[[220,60]],2.6,dict(grasp_z_mm=100))
        self.assertNotEqual(a,2)

    def test_low_restart_raises_then_goes_to_latched_next(self):
        x=controller();q=np.array([50.,20.,180.]);x.locked=0;x.anchor=np.array([150.,0.])
        a,q=x.step(q,1,[[154,0]],1,dict(grasp_z_mm=100),closing=True)
        self.assertEqual(a,5);self.assertEqual(x.next_stop,1)
        while q[1]>1:
            a,q=x.step(q,x.last_stamp+.04,[[154,0]],x.last_stamp+.04,dict(grasp_z_mm=100))
            self.assertEqual(a,5)
        a,q=x.step(q,x.last_stamp+.04,[[154,0]],x.last_stamp+.04,dict(grasp_z_mm=100))
        self.assertEqual(a,1);self.assertEqual(x.next_stop,1)
        self.assertEqual(x.phase,'move_next_stop')

    def test_four_second_move_waits_for_visual_stop(self):
        x=controller();x.next_stop=1;x.index=1
        q=x.observers[1].copy()
        for n in range(110):
            t=n*.04
            action,q=x.step(q,t,[],t,dict(grasp_z_mm=100))
            self.assertEqual(x.next_stop,1)
            self.assertNotEqual(action,2)
        self.assertGreaterEqual(x.next_wait,8.)
        # 超过旧4秒边界仍等目标，新目标第一帧绝不直接下降闭合。
        action,q=x.step(q,4.4,[[220,60]],4.4,dict(grasp_z_mm=100))
        self.assertNotEqual(action,2)
        self.assertIsNone(x.anchor)

    def test_missing_calibration_rejected(self):
        x=controller()
        with self.assertRaises(ValueError): IndexedStopPick(None,x.g,x.l)

    def test_search_actually_visits_all_three(self):
        x=controller();q=np.array([40.,0.,180.]);seen=set()
        for n in range(160):
            action,q=x.step(q,n*.04,[],n*.04,dict(grasp_z_mm=100))
            self.assertEqual(action,1);self.assertEqual(q[1],0)
            seen.update(x.visited)
        self.assertEqual(seen,{0,1,2})
        # 本坐标中从近侧(0)顺时针转到正Y远侧(1)，再负Y远侧(2)。
        self.assertEqual([x.next_index(i) for i in range(3)],[1,2,0])

    def test_moving_target_never_descends_or_closes(self):
        x=controller();q=np.array([50.,0.,180.])
        for n in range(40):
            point=np.array([150.,-15+(n%20)*1.5])
            a,q=x.step(q,n*.04,[point],n*.04,dict(grasp_z_mm=100))
            self.assertNotEqual(a,2);self.assertEqual(q[1],0)

    def test_duplicate_frames_cannot_prove_stopped(self):
        x=controller();q=np.array([50.,0.,180.])
        x.step(q,1,[np.array([150.,0])],1,dict(grasp_z_mm=100))
        for i in range(10):self.assertIsNone(x.step(q,1,[[150,0]],1.01,dict(grasp_z_mm=100)))
        self.assertIsNone(x.anchor)

    def test_stationary_target_camera_moves_then_closes(self):
        x=controller();q=np.array([40.,0.,180.]);point=np.array([150.,0.,100.])
        closed=False
        for n in range(100):
            # 曝光姿态变化，但像素反解的基座点不变。
            uv=x.g.project(point,q)
            measured=pixel_to_base(uv,x.g.k,x.g.camera(q),100)[:2]
            a,q=x.step(q,n*.04,[measured],n*.04,dict(grasp_z_mm=100))
            if a==2:closed=True;break
        self.assertTrue(closed)
        a,goal=x.step(q,(n+1)*.04,[[155,0]],(n+1)*.04,dict(grasp_z_mm=100),closing=True)
        self.assertEqual(a,5);self.assertLess(goal[1],q[1])
        np.testing.assert_allclose(goal[[0,2]],q[[0,2]])

    def test_loss_during_descent_raises_before_search(self):
        x=controller();q=np.array([50.,20.,180.])
        a,goal=x.step(q,1,[],1,dict(grasp_z_mm=100))
        self.assertEqual(a,5);self.assertLess(goal[1],q[1])
        np.testing.assert_allclose(goal[[0,2]],q[[0,2]])

    def test_small_stop_offset_uses_image_not_nominal_center(self):
        x=controller();q=np.array([50.,0.,180.]);p=np.array([154.,3.])
        for n in range(100):
            a,q=x.step(q,n*.04,[p],n*.04,dict(grasp_z_mm=100))
            if a==2:break
        self.assertEqual(a,2)
        self.assertLess(np.linalg.norm(x.g.tool(q)[:2,3]-p),2)

if __name__=='__main__':unittest.main()
