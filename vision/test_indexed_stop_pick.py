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
    c['limits']['max_prediction']=max(c['limits']['max_prediction'],frame_age+c['limits']['close_seconds'])
    c['validated_joint_box']=[[1,190],[0,135],[130,230]]
    g=Geometry(c)
    points=[[150,0],[220,60],[220,-60]]
    return IndexedStopPick(dict(validated=True,centers_xy_mm=points,overview_enabled=overview),g,Limits(**c['limits']))


class IndexedTests(unittest.TestCase):
    def test_local_loss_does_not_issue_predicted_movement(self):
        x=controller(overview=True)
        x.center_only=x.direct_grasp=True
        x.loss_return_overview=False
        x.overview_pending=False
        x.locked=0
        q=x.overview_pose.copy()
        x.tracking_point=x.centers[0].copy()
        x.tracking_stamp=1.
        x.tracking_omega=-1.
        result=x.step(q,1.05,[],1.05,dict(grasp_z_mm=100))
        self.assertIsNone(result)
        self.assertFalse(x.overview_pending)

    def test_motion_prediction_requires_consistent_rotation(self):
        x=controller()
        def point(angle):
            a=np.radians(angle)
            return x.disk_center+100*np.array([np.cos(a),np.sin(a)])
        x.samples.extend([(1.,point(0)),(1.1,point(-.6))])
        self.assertEqual(x.confirmed_tracking_omega(1.2,point(-1.2)),0.)
        x.samples.clear()
        x.samples.extend([(1.,point(0)),(1.1,point(-2))])
        self.assertEqual(x.confirmed_tracking_omega(1.2,point(-8)),0.)
        self.assertLess(x.confirmed_tracking_omega(1.2,point(-4)),0.)

    def test_four_second_rotation_prediction_at_different_frame_rates(self):
        for dt in (1/120, .025, .03, 1/30, .04, .06, .1, .2, .35):
            with self.subTest(dt=dt):
                x=controller(frame_age=.5)
                def point(t):
                    a=-np.radians(30.)*t
                    return x.disk_center+100*np.array([np.cos(a),np.sin(a)])
                x.samples.extend([(0.,point(0)),(dt,point(dt))])
                self.assertAlmostEqual(x.confirmed_tracking_omega(2*dt,point(2*dt)),
                                       -np.radians(30.),places=7)

    def test_four_second_rotation_with_two_or_four_second_stops(self):
        for dwell in (2.,4.):
            for dt in (.025, .04, .1, .2):
                with self.subTest(dwell=dwell,dt=dt):
                    x=controller(frame_age=.5)
                    # 保持同一个控制配置；现场停2秒或4秒均不依赖配置倒计时。
                    cycle=4.+dwell
                    def point(t):
                        moving=4*int(t//cycle)+min(t%cycle,4.)
                        a=-np.radians(30.)*moving
                        return x.disk_center+100*np.array([np.cos(a),np.sin(a)])
                    for i in range(round((cycle+4)/dt)+1):
                        t=round(i*dt,8)
                        omega=x.confirmed_tracking_omega(t,point(t))
                        if 2*dt<=t<=4. or cycle+2*dt+1e-7<=t<=cycle+4.:
                            self.assertAlmostEqual(omega,-np.radians(30.),places=6)
                        elif 4.+dt+1e-7<=t<=cycle:
                            self.assertEqual(omega,0.)
                        x.samples.append((t,point(t)))
                        while len(x.samples)>4:x.samples.popleft()

    def test_prediction_rejects_reverse_jitter_and_stale_segments(self):
        for angles,times in [((0,1,2),(0,.03,.06)),
                             ((0,-1,0),(0,.03,.06)),
                             ((0,-.1,-.2),(0,.03,.06)),
                             ((0,-3,-6),(0,.6,.7)),
                             ((0,-3,-6),(0,0,.1))]:
            x=controller(frame_age=.5)
            def point(a):
                return x.disk_center+100*np.array([np.cos(np.radians(a)),np.sin(np.radians(a))])
            x.samples.extend([(times[0],point(angles[0])),(times[1],point(angles[1]))])
            self.assertEqual(x.confirmed_tracking_omega(times[2],point(angles[2])),0.)

    def test_loss_returns_overview_without_predicted_chase(self):
        x=controller(overview=True)
        x.center_only=x.direct_grasp=x.loss_return_overview=True
        x.overview_pending=False
        x.locked=0
        q=x.overview_pose.copy()
        x.tracking_point=x.centers[0].copy();x.tracking_stamp=1.
        x.tracking_omega=-1.
        x.step(q,1.05,[],1.05,dict(grasp_z_mm=100))
        for t in (1.15,1.25,1.35):
            x.step(q,t,[],t,dict(grasp_z_mm=100))
        self.assertTrue(x.overview_pending)
        self.assertIsNone(x.tracking_point)
        self.assertIsNone(x.locked)


    def test_tracking_gain_uses_frame_interval_and_preserves_deadband(self):
        # 相同0.3秒时间，低帧率不应因为少执行几次P控制而明显落后。
        errors=[]
        for dt in (.03,.06,.10,.15):
            x=controller();q=np.array([80.,0.,180.]);point=x.g.tool(q)[:2,3]+[10.,0.]
            x.tracking_interval=dt
            for _ in range(round(.30/dt)):
                q=x.visual_goal(q,point,150.)
            errors.append(np.linalg.norm(point-x.g.tool(q)[:2,3]))
            self.assertGreaterEqual(errors[-1],x.l.capture_error*.5-1e-7)
        self.assertLess(max(errors)-min(errors),.001)

    def test_tracking_gain_does_not_jump_after_long_gap(self):
        x=controller();q=np.array([80.,0.,180.]);point=x.g.tool(q)[:2,3]+[25.,0.]
        x.tracking_interval=.15;a=x.visual_goal(q,point,150.)
        x.tracking_interval=10.;b=x.visual_goal(q,point,150.)
        np.testing.assert_allclose(a,b)

    def test_direction_search_projects_only_approach_point(self):
        x=controller();x.orbit_direction_search=True
        for angle in np.linspace(-np.pi,np.pi,25):
            delta=np.array([np.cos(angle),np.sin(angle)])
            point=x.disk_center+delta*83.
            before=point.copy()
            goal=x.direction_search_point(point)
            np.testing.assert_allclose(goal,x.disk_center+delta*100.)
            np.testing.assert_array_equal(point,before)
        np.testing.assert_allclose(x.direction_search_point(x.disk_center),x.disk_center)
        x.orbit_direction_search=False
        np.testing.assert_allclose(x.direction_search_point(point),point)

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
        self.assertLess(np.linalg.norm(movement),.70*np.linalg.norm(error))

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

    def test_inner_false_target_is_rejected_without_retracting_push(self):
        for depth in (0.,20.):
            x=controller();x.direct_grasp=x.center_only=True
            pose=np.array([60.,depth,180.]);point=np.array([90.,0.])
            self.assertEqual(x.on_disk([point]),[])
            action,goal=x.direct_step(pose,pose,point,112.,False,False)
            self.assertEqual(action,5 if depth else 0)
            np.testing.assert_allclose(goal[[0,2]],pose[[0,2]])
            self.assertLessEqual(goal[1],pose[1])
            self.assertFalse(x.direct_descent_active)

    def test_overview_does_not_select_inner_false_target(self):
        x=controller(overview=True);x.center_only=x.direct_grasp=True
        pose=x.overview_pose.copy()
        action,goal=x.overview_step(pose,1.,[np.array([90.,0.])],None)
        np.testing.assert_allclose(goal,pose)
        self.assertTrue(x.overview_pending)
        self.assertEqual(x.phase,'overview_observe')

    def test_real_inward_motion_still_updates_push(self):
        x=controller();x.direct_grasp=x.center_only=True
        pose=np.array([80.,0.,180.]);point=np.array([150.,0.])
        x.filtered_point=point.copy()
        action,goal=x.direct_step(pose,pose,point,112.,False,False)
        self.assertEqual(action,1)
        self.assertLess(goal[0],pose[0])
        self.assertGreater(goal[0],x.g.c['validated_joint_box'][0][0])

    def test_moving_prediction_does_not_bypass_coordinate_filter(self):
        x=controller();x.direct_grasp=x.center_only=True;x.tracking_omega=-.5
        pose=np.array([50.,0.,180.]);center=np.array([180.,20.])
        x.filtered_point=center.copy();goals=[]
        for jitter in (-2.,2.,-2.,2.):
            point=center+[jitter,0.]
            _,goal=x.direct_step(pose,pose,point,112.,False,False,point+[2.,0.])
            goals.append(goal)
        for goal in goals[1:]:np.testing.assert_allclose(goal,goals[0])

    def test_inner_prediction_uses_valid_measurement_instead(self):
        x=controller();x.direct_grasp=x.center_only=True;x.tracking_omega=-.5
        pose=np.array([50.,0.,180.]);point=np.array([150.,0.])
        x.filtered_point=point.copy()
        _,goal=x.direct_step(pose,pose,point,112.,False,False,np.array([90.,0.]))
        np.testing.assert_allclose(goal[[0,2]],pose[[0,2]])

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

    def test_stationary_direct_grasp_attempts_descent_at_push_limit(self):
        x=controller()
        x.direct_grasp=x.center_only=True
        point=np.array([310.,0.])
        pose=np.array([190.,0.,180.])
        for stamp in np.arange(1.,1.81,.04):
            _,goal=x.step(pose,stamp,[point],stamp,dict(grasp_z_mm=100))
        self.assertEqual(x.tracking_omega,0.)
        self.assertTrue(x.direct_descent_active)
        self.assertGreater(goal[1],0.)
        self.assertLessEqual(goal[0],190.)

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

    def test_direct_grasp_requires_stopped_fresh_target_before_closing(self):
        x=controller(frame_age=.30)
        x.direct_grasp=True
        x.require_stopped_grasp=True
        pose=x.observers[0].copy()
        material=dict(grasp_z_mm=115.)
        center=x.g.tool(pose)[:2,3]
        for stamp in (0.,.10,.20,.30):
            _,goal=x.step(pose,stamp,[center+[stamp*30,0]],stamp,material)
            self.assertEqual(goal[1],0.)
        x.reset_observation()
        for stamp in np.arange(1.,1.81,.04):
            x.step(pose,stamp,[center],stamp,material)
        self.assertTrue(x.direct_descent_active)
        at_depth=pose.copy()
        at_depth[1]=35.
        at_depth[0]=x.g.inverse(center,115.,pose[2])[0]
        self.assertIsNotNone(x.direct_height_goal(at_depth,1.81))
        self.assertIsNone(x.direct_height_goal(at_depth,2.20))
        x.samples.append((1.84,center+[8.,0]))
        x.tracking_point=center+[8.,0]
        self.assertIsNone(x.direct_height_goal(at_depth,1.84))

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
