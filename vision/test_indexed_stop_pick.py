"""三停位策略离线测试：不连接相机、串口或网络。"""
import unittest
import numpy as np
from indexed_stop_pick import IndexedStopPick
from dynamic_pick_service import Geometry
from dynamic_grasp import Limits,pixel_to_base
from test_dynamic_pick_service import calibration


def controller(overview=False, frame_age=.12):
    c=calibration()
    c['limits']['max_frame_age']=frame_age
    c['validated_joint_box']=[[1,190],[0,135],[130,230]]
    g=Geometry(c)
    points=[[150,0],[220,60],[220,-60]]
    return IndexedStopPick(dict(validated=True,centers_xy_mm=points,overview_enabled=overview),g,Limits(**c['limits']))


class IndexedTests(unittest.TestCase):
    def test_local_reacquire_does_not_pull_back_after_point_gate_expires(self):
        x=controller();q=np.array([80.,0.,180.]);p=np.array([200.,10.])
        _,q=x.step(q,1.,[p],1.,dict(grasp_z_mm=100))
        before=q.copy()
        for i in range(1,15):
            feedback=before.copy()
            if i>1:feedback[0]+=.35*(-1)**i
            a,q=x.step(feedback,1.+i*.04,[],1.+i*.04,dict(grasp_z_mm=100))
            np.testing.assert_allclose(q,before)
            self.assertIsNone(x.travel_step(q))
            self.assertEqual(a,1)
        self.assertEqual(x.phase,'target_missing_hold')

    def test_visual_p_reduces_error_without_full_jump(self):
        x=controller();q=np.array([80.,0.,180.]);tool=x.g.tool(q)[:2,3]
        point=tool+[20.,10.]
        goal=x.visual_goal(q,point,150.)
        actual=x.g.tool(goal)[:2,3]
        movement=actual-tool;error=point-tool
        # 保持沿误差方向、增强远端追近但不一步跳到目标。
        np.testing.assert_allclose(movement[0]/error[0],movement[1]/error[1])
        self.assertGreater(np.linalg.norm(movement),.35*(np.linalg.norm(error)-x.l.capture_error*.5))
        self.assertLess(np.linalg.norm(movement),.55*np.linalg.norm(error))

    def test_visual_deadband_holds_xy_but_allows_descent(self):
        x=controller();q=np.array([80.,0.,180.]);tool=x.g.tool(q)[:2,3]
        goal=x.visual_goal(q,tool+[x.l.capture_error*.4,0.],100.)
        np.testing.assert_allclose(x.g.tool(goal)[:2,3],tool)
        self.assertAlmostEqual(x.g.tool(goal)[2,3],100.)

    def test_visual_p_converges_into_capture_tolerance(self):
        x=controller();q=np.array([80.,0.,180.]);point=x.g.tool(q)[:2,3]+[20.,10.]
        previous=float('inf')
        for _ in range(40):
            q=x.visual_goal(q,point,150.)
            error=np.linalg.norm(point-x.g.tool(q)[:2,3])
            self.assertLessEqual(error,previous+1e-9)
            previous=error
        self.assertLess(error,x.l.capture_error)

    def test_filter_does_not_make_jitter_pass_stop_gate(self):
        x=controller();q=np.array([80.,0.,180.]);base=np.array([200.,0.])
        x.stop_spread=.1
        for i in range(20):
            point=base+[0.,.5 if i%2 else -.5]
            a,q=x.step(q,1.+i*.04,[point],1.+i*.04,dict(grasp_z_mm=100))
            self.assertNotIn(a,(2,4))
            self.assertEqual(q[1],0.)
        self.assertLess(abs(x.filtered_point[1]),.5)

    def test_extra_candidate_before_stable_keeps_target(self):
        x=controller();q=np.array([80.,0.,180.]);point=np.array([200.,10.])
        _,q=x.step(q,1.,[point],1.,dict(grasp_z_mm=100))
        a,q=x.step(q,1.04,[point+[40.,0.],point],1.04,dict(grasp_z_mm=100))
        self.assertEqual(x.phase,'observe_stop')
        self.assertEqual(len(x.samples),2)
        np.testing.assert_allclose(x.samples[-1][1],point)
        self.assertNotEqual(a,2)

    def test_short_loss_holds_then_reacquires_without_observer_return(self):
        x=controller();q=np.array([80.,0.,180.]);point=np.array([200.,10.])
        _,q=x.step(q,1.,[point],1.,dict(grasp_z_mm=100))
        before=q.copy()
        a,q=x.step(q,1.04,[],1.04,dict(grasp_z_mm=100))
        np.testing.assert_allclose(q,before)
        self.assertEqual(x.phase,'target_missing_hold')
        self.assertIsNone(x.travel_step(q))
        a,q=x.step(q,1.08,[point,point+[40.,0.]],1.08,dict(grasp_z_mm=100))
        self.assertEqual(x.phase,'observe_stop')
        self.assertEqual(len(x.samples),1)  # 漏检帧不能充当停稳证据。

    def test_persistent_loss_eventually_resumes_search(self):
        x=controller();q=np.array([80.,0.,180.])
        _,q=x.step(q,1.,[[200.,10.]],1.,dict(grasp_z_mm=100))
        for i in range(1,25):
            a,q=x.step(q,1.+i*.04,[],1.+i*.04,dict(grasp_z_mm=100))
            self.assertNotIn(a,(2,4))
        self.assertIsNone(x.tracking_point)
        self.assertEqual(x.phase,'scan')

    def test_local_reacquire_recovers_same_stop_with_extra_candidates(self):
        x=controller(frame_age=.30);q=x.observers[1].copy()
        point=x.centers[1].copy();material=dict(grasp_z_mm=100.)
        x.step(q,0.,[point],.17,material)
        shifted=point+[6.,0.];distractor=point+[0.,27.]
        _,hold=x.step(q,.155,[distractor,shifted],.325,material)
        self.assertEqual(x.phase,'target_missing_hold')
        self.assertEqual(len(x.samples),0)
        np.testing.assert_allclose(hold,q)
        x.step(q,.31,[shifted+[.2,0.],distractor],.48,material)
        self.assertEqual(x.index,1)
        self.assertEqual(len(x.samples),1)
        np.testing.assert_allclose(x.tracking_point,shifted+[.2,0.])
        self.assertIsNone(x.reacquire_started)

    def test_ambiguous_unlocked_view_gets_two_frames_before_moving(self):
        x=controller();x.index=1;q=x.observers[1].copy()
        point=x.centers[1]+[7.,0.];distractor=x.centers[1]+[0.,25.]
        material=dict(grasp_z_mm=100.)
        x.step(q,0.,[distractor,point],0.,material)
        self.assertEqual(x.phase,'target_missing_hold')
        self.assertIsNone(x.travel_step(q))
        x.step(q,.08,[point,distractor],.08,material)
        self.assertEqual(x.locked,1)
        np.testing.assert_allclose(x.tracking_point,point)

    def test_next_stop_observer_does_not_pull_back_after_detection(self):
        x=controller();x.index=x.next_stop=1;q=x.observers[1].copy()
        point=x.centers[1]+[18.,0.];material=dict(grasp_z_mm=100.)
        _,goal=x.step(q,0.,[point],0.,material)
        self.assertGreater(goal[0]-q[0],2.)
        self.assertIsNone(x.next_stop)
        _,updated=x.step(goal,.08,[point],.08,material)
        self.assertEqual(x.phase,'observe_stop')
        self.assertGreater(updated[0],goal[0])

    def test_travel_lift_zero_feedback_noise(self):
        x=controller()
        q=np.array([136.20,-.01,180.])
        action,goal=x.travel_step(q)
        self.assertEqual(action,1)
        self.assertGreaterEqual(goal[1],0.)
        self.assertEqual(q[1],-.01)  # 原始记录不被修改。
        for lift in (-.5,-.16,-.10,-.07,-.06,-.01,0.):
            q=np.array([60.,lift,180.])
            action,goal=x.step(q,1.+lift,[[150.,0.]],1.+lift,dict(grasp_z_mm=100))
            self.assertGreaterEqual(goal[1],0.)

    def test_negative_lift_feedback_does_not_allow_negative_commands(self):
        x=controller()
        np.testing.assert_allclose(x.bounded(np.array([60.,-.51,180.]),np.array([70.,0.,180.])),[70.,0.,180.])
        with self.assertRaises(ValueError):
            x.bounded(np.array([60.,0.,180.]),np.array([70.,-.01,180.]))

    def test_push_limit_feedback_overshoot_keeps_command_in_range(self):
        x=controller();limit=x.g.c['validated_joint_box'][0][1]
        pose=np.array([limit+.11,0.,180.])
        point=x.g.tool(pose)[:2,3]+[10.,0.]
        action,goal=x.step(pose,1.,[point],1.,dict(grasp_z_mm=100.))
        self.assertEqual(action,1)
        self.assertEqual(goal[0],limit)
        self.assertAlmostEqual(pose[0],limit+.11)
        np.testing.assert_allclose(x.bounded(np.array([limit+.23,0.,180.]),goal),goal)

    def test_unreachable_push_tracks_to_limit_and_attempts_close(self):
        x=controller()
        # 目标仍在盘内，但反解前推超过该测试夹具的190mm限位。
        point=np.array([310.,0.])
        self.assertEqual(len(x.on_disk([point])),1)
        q=np.array([170.,0.,180.])
        for n in range(60):
            action,q=x.step(q,n*.04,[point],n*.04,dict(grasp_z_mm=100))
            self.assertLessEqual(q[0],190.)
            if action==2:
                break
        self.assertEqual(action,2)
        self.assertAlmostEqual(q[0],190.)
        self.assertEqual(x.requested_push_mm,210.)
        np.testing.assert_allclose(x.anchor,point)
        self.assertNotEqual(x.phase,'scan')

    def test_push_saturation_preserves_other_axis_limits(self):
        x=controller();q=np.array([170.,0.,180.])
        goal=x.bounded(q,np.array([210.,0.,180.]))
        self.assertEqual(goal[0],190.)
        with self.assertRaises(ValueError):
            x.bounded(q,np.array([210.,0.,300.]))
        with self.assertRaises(ValueError):
            x.bounded(q,np.array([210.,150.,180.]))

    def test_search_travel_does_not_depend_on_image_processing(self):
        x=controller(overview=True)
        q=x.overview_pose.copy()
        x.overview_step(q,1.,[x.centers[0]],{'1':[x.centers[0]]})
        self.assertFalse(x.overview_pending)
        for _ in range(30):
            decision=x.travel_step(q)
            if decision is None:break
            action,q=decision
            self.assertEqual(action,1)
            self.assertEqual(q[1],x.safe)
        np.testing.assert_allclose(q,x.observers[0],atol=1)
        self.assertIsNone(x.travel_step(q))
        self.assertFalse(x.samples)  # 移动过程不能伪造停稳证据。
        self.assertIsNone(x.travel_step(x.overview_pose,closing=True))
        low=x.overview_pose.copy();low[1]=20
        self.assertIsNone(x.travel_step(low))

    def test_center_without_target_falls_back_to_traversal(self):
        x=controller(overview=True)
        self.assertIsNotNone(x.overview_pose)
        q=x.overview_pose.copy()
        x.overview_step(q,1.,[],{})
        self.assertTrue(x.overview_pending)
        action,goal=x.overview_step(q,1.3,[],{})
        self.assertFalse(x.overview_pending)
        self.assertEqual(x.overview_reason,'partial_or_empty_fov')
        self.assertEqual(action,1)
        self.assertEqual(x.phase,'overview_to_stop')
        self.assertGreater(np.linalg.norm(goal-q),0)

    def test_visible_target_relocks_without_travelling_to_another_stop(self):
        x=controller();q=np.array([50.,0.,180.]);x.locked=0
        x.anchor=x.tracking_point=np.array([150.,0.])
        material=dict(grasp_z_mm=100)
        a,goal=x.step(q,1.,[[220,60]],1.,material)
        self.assertEqual(x.phase,'target_missing_hold')
        np.testing.assert_allclose(goal,q)
        a,goal=x.step(q,1.08,[[220,60]],1.08,material)
        self.assertEqual(x.phase,'observe_stop')
        self.assertEqual(x.locked,1)
        self.assertIsNone(x.next_stop)
        self.assertNotEqual(a,2)

    def test_low_shift_raises_then_reacquires_same_stop(self):
        x=controller();q=np.array([50.,20.,180.]);x.locked=0;x.anchor=np.array([150.,0.])
        a,q=x.step(q,1,[[154,0]],1,dict(grasp_z_mm=100),closing=True)
        self.assertEqual(a,5);self.assertIsNone(x.next_stop)
        while q[1]>1:
            a,q=x.step(q,x.last_stamp+.04,[[154,0]],x.last_stamp+.04,dict(grasp_z_mm=100))
            self.assertEqual(a,5)
        a,q=x.step(q,x.last_stamp+.04,[[154,0]],x.last_stamp+.04,dict(grasp_z_mm=100))
        self.assertEqual(a,1);self.assertIsNone(x.next_stop)
        self.assertEqual(x.index,0)
        self.assertEqual(x.phase,'observe_stop')

    def test_restart_after_descent_command_waits_for_top_before_travel(self):
        x=controller();q=x.observers[0].copy();x.locked=0;x.anchor=np.array([150.,0.])
        x.phase='align_descend'  # 下降指令已经发出，编码器还没看到。
        action,goal=x.step(q,1.,[[154,0]],1.,dict(grasp_z_mm=100))
        self.assertEqual(action,5)
        np.testing.assert_allclose(goal[[0,2]],q[[0,2]])
        q[1]=.7  # 旧1mm容差会放行横移，此时仍在抬升。
        action,goal=x.step(q,1.04,[[154,0]],1.04,dict(grasp_z_mm=100))
        self.assertEqual(action,5)
        q[1]=-.07
        action,goal=x.step(q,1.08,[[154,0]],1.08,dict(grasp_z_mm=100))
        self.assertEqual(action,1)
        self.assertEqual(x.phase,'observe_stop')
        self.assertEqual(goal[1],0.)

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

    def test_slow_near_target_tracks_xy_during_early_descent(self):
        x=controller(frame_age=.30);q=x.observers[0].copy()
        point=x.g.tool(q)[:2,3]+[4.,1.]
        material=dict(grasp_z_mm=132.)
        x.step(q,0.,[point],.17,material)
        _,waiting=x.step(q,.155,[point+[.2,0.]],.325,material)
        self.assertEqual(waiting[1],0.)
        action,goal=x.step(q,.31,[point+[.4,0.]],.48,material)
        self.assertEqual(action,1)
        self.assertEqual(x.phase,'track_approach')
        self.assertIsNone(x.anchor)
        self.assertGreater(goal[0],q[0])
        self.assertGreater(goal[1],q[1])
        self.assertGreaterEqual(x.g.tool(goal)[2,3],142.)
        action,retreat=x.step(goal,.465,[point+[2.4,0.]],.635,material)
        self.assertEqual(action,5)
        self.assertLess(retreat[1],goal[1])

    def test_push_holds_near_radius_then_resumes_on_real_error(self):
        x=controller(frame_age=.30);q=x.observers[0].copy()
        point=x.g.tool(q)[:2,3].copy();material=dict(grasp_z_mm=132.)
        _,first=x.step(q,0.,[point],.17,material)
        feedback=q.copy();feedback[0]+=.25
        _,held=x.step(feedback,.155,[point+[.3,0.]],.325,material)
        self.assertAlmostEqual(held[0],first[0])
        _,tracking=x.step(feedback,.31,[point+[2.4,0.]],.48,material)
        self.assertGreater(tracking[0],first[0])

    def test_stationary_at_live_frame_rate_descends_and_closes(self):
        x=controller(frame_age=.30);q=x.observers[0].copy();point=x.g.tool(q)[:2,3]+[1.7,0.]
        # 现场结果约140–200ms一帧，四帧不可能全落在160ms内。
        for n in range(20):
            stamp=n*.155
            action,q=x.step(q,stamp,[point],stamp+.17,dict(grasp_z_mm=100))
            if action==2:break
        self.assertEqual(action,2)

    def test_aligned_descent_holds_xy_through_small_detection_and_feedback_changes(self):
        x=controller(frame_age=.30);q=x.observers[0].copy();point=x.g.tool(q)[:2,3]+[1.7,0.]
        for n in range(4):
            stamp=n*.155
            action,goal=x.step(q,stamp,[point],stamp+.17,dict(grasp_z_mm=100))
        self.assertGreater(goal[1],x.safe)
        np.testing.assert_allclose(goal[[0,2]],q[[0,2]])
        feedback=goal.copy();feedback[0]+=.15
        action,updated=x.step(feedback,.62,[point+[-.1,.2]],.79,dict(grasp_z_mm=100))
        self.assertEqual(action,1)
        np.testing.assert_allclose(updated[[0,2]],goal[[0,2]])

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

    def test_direct_grasp_descends_without_stop_gate_and_closes_at_4mm(self):
        x=controller(frame_age=.30);x.direct_grasp=True;x.l.capture_error=4.
        pose=x.observers[0].copy();material=dict(grasp_z_mm=115.)
        center=x.g.tool(pose)[:2,3]
        _,goal=x.step(pose,0.,[center],.12,material)
        self.assertEqual(goal[1],0.)
        action,goal=x.step(pose,.15,[center+[3.8,0]],.27,material)
        self.assertEqual(action,1)
        self.assertEqual(goal[1],10.)
        self.assertEqual(len(x.samples),2)
        action,next_goal=x.step(goal,.20,[center+[9.,0]],.32,material)
        self.assertEqual(action,1)
        self.assertGreater(next_goal[1],goal[1])  # 偏差变大时继续下降并对中。
        self.assertIsNone(x.step(goal,.25,[center+[23.,0]],.37,material))
        self.assertEqual(x.phase,'track_gap_hold')
        at_depth=pose.copy();at_depth[1]=35.
        # 模拟到目标高度后识别为空、帧过期，及超过旧的300ms窗口才重新接上。
        self.assertIsNone(x.step(at_depth,.34,[],.48,material))
        self.assertIsNone(x.step(at_depth,.40,[center],.75,material))
        self.assertEqual(x.direct_grasp_z,115.)
        action,goal=x.step(at_depth,.70,[center+[3.8,0]],.82,material)
        self.assertEqual(action,2)
        self.assertEqual(goal[1],35.)

    def test_small_stop_offset_uses_image_not_nominal_center(self):
        x=controller();q=np.array([50.,0.,180.]);p=np.array([154.,3.])
        for n in range(100):
            a,q=x.step(q,n*.04,[p],n*.04,dict(grasp_z_mm=100))
            if a==2:break
        self.assertEqual(a,2)
        self.assertLess(np.linalg.norm(x.g.tool(q)[:2,3]-p),2)

    def test_disk_target_outside_old_stop_windows_can_be_grasped(self):
        x=controller();q=x.observers[0].copy();p=np.array([190.,0.])
        self.assertGreater(np.min(np.linalg.norm(x.centers-p,axis=1)), 20.)
        for n in range(100):
            action,q=x.step(q,n*.04,[p],n*.04,dict(grasp_z_mm=100))
            if action==2:break
        self.assertEqual(action,2)
        np.testing.assert_allclose(x.g.tool(q)[:2,3],p,atol=2.)

    def test_disk_boundary_in_base_coordinates(self):
        x=controller(); edge=x.disk_center + [150., 0.]
        outside=x.disk_center + [150.1, 0.]
        np.testing.assert_allclose(x.on_disk([edge,outside]),[edge])

if __name__=='__main__':unittest.main()
