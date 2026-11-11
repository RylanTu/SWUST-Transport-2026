"""纯几何/运动学测试，明确使用假设包络和速度，不接触硬件。"""
import math
import unittest
from dataclasses import replace
import numpy as np
from raw_pick_escape_planner import (EscapeModel, JointCurve, make_curve,
                                    check_curve, obstacle_arc_distance, plan_escape, plan_return)


def model(speed=30.):
    return EscapeModel((242.62275120270732,0),115.74828255,1.059669354,
                       283.5,1.,(1.,200.),(0.,360.),100.,25.,25.,5.,5.,3.,
                       speed,200.,120.)


def at_phase(m, degrees):
    a = math.radians(degrees)
    xy = np.array(m.center)+m.orbit*np.array([math.cos(a),math.sin(a)])
    q = [(np.linalg.norm(xy)-m.base)/m.push_scale,
         m.yaw_zero+math.degrees(math.atan2(xy[1],xy[0]))/m.yaw_sign]
    return q,xy


class EscapeTests(unittest.TestCase):
    def test_clockwise_arc_includes_stop_start(self):
        m=model()
        for angle in (-60,-45,-30,-15,0):
            xy=np.array(m.center)+100*np.array([math.cos(math.radians(angle)),math.sin(math.radians(angle))])
            self.assertLess(obstacle_arc_distance(xy,np.array(m.center),100,0,2,m),1e-4)

    def test_extra_elapsed_never_improves_clearance(self):
        m=model();q,xy=at_phase(m,180)
        curve=make_curve([q,q,[55,230],[55,230]],m)
        self.assertLessEqual(check_curve(curve,xy,2,m),check_curve(curve,xy,0,m)+1e-9)

    def test_near_exit_exists_and_checks_dense_actual_starts(self):
        m=model();q,xy=at_phase(m,180)
        route=plan_escape(q,xy,.5,m)
        self.assertIsNotNone(route)
        curve=route['curve']
        np.testing.assert_allclose(curve.sample(0),q,atol=1e-9)
        np.testing.assert_allclose(curve.sample(curve.seconds),curve.control[-1],atol=1e-9)
        times=np.linspace(0,curve.seconds,3001)
        joints=curve.sample(times)
        speed=np.max(np.abs(np.diff(joints,axis=0)),axis=0)/(times[1]-times[0])
        self.assertLessEqual(speed[0],m.push_speed_mm_s+1e-6)
        self.assertLessEqual(speed[1],m.yaw_speed_deg_s+1e-6)
        # 独立计算静止、连续转、延迟启动、途中停止，不复用arc距离验收函数。
        positions=m.xy(joints)
        absolute=times+.5
        motions=[np.zeros_like(times),absolute,np.maximum(0,absolute-.7),np.minimum(absolute,.9)]
        for motion in motions:
            for sign in (-1,1):
                angles=math.pi+sign*2*math.pi/3-np.radians(m.clockwise_speed_max_deg_s)*motion
                obstacle=np.array(m.center)+100*np.column_stack([np.cos(angles),np.sin(angles)])
                gap=np.linalg.norm(positions-obstacle,axis=1).min()
                self.assertGreater(gap,m.tool_radius+m.obstacle_radius+m.margin)

    def test_reject_held_start_colliding_with_inferred_obstacle(self):
        m=model(0);_,xy=at_phase(m,180)
        obstacle_q,_=at_phase(m,60)
        curve=JointCurve(np.array([obstacle_q]*4),1)
        self.assertLess(check_curve(curve,xy,0,m),0)

    def test_far_point_is_not_clamped_to_limit(self):
        m=model();q,xy=at_phase(m,0)
        self.assertGreater(q[0],200)
        self.assertIsNone(plan_escape(q,xy,0,m))

    def test_unknown_phase_or_stale_target_not_accepted(self):
        m=model();q,xy=at_phase(m,180)
        self.assertIsNone(plan_escape(q,xy+[0,30],0,m))
        self.assertIsNone(plan_escape(q,xy,20,m))

    def test_bounds_and_invalid_input(self):
        m=model();q,xy=at_phase(m,180)
        self.assertIsNone(make_curve([q,[201,280],q,q],m))
        with self.assertRaises(ValueError): plan_escape(q,xy,-1,m)
        with self.assertRaises(ValueError): replace(m,clockwise_speed_max_deg_s=-1)
        with self.assertRaises(ValueError): JointCurve(np.zeros((4,2)),0)

    def test_whole_return_is_checked_separately_from_exit(self):
        m=model();q,xy=at_phase(m,60)
        self.assertIsNotNone(plan_escape(q,xy,.5,m))
        # 此候选集合在不确定启停条件下没有整路解，不能拿出口通过替代。
        self.assertIsNone(plan_return(q,xy,.5,(55,155.2),m))

    def test_full_return_end_and_sudden_start_stop(self):
        m=replace(model(),yaw_speed_deg_s=240)
        q,xy=at_phase(m,300)
        route=plan_return(q,xy,.5,(55,155.2),m)
        self.assertIsNotNone(route)
        c=route['curve']
        np.testing.assert_allclose(c.sample(c.seconds),[55,155.2],atol=1e-9)
        t=np.linspace(0,c.seconds,5001)
        positions=m.xy(c.sample(t));elapsed=t+.5
        for start in (0,.3,.7,1.2,5):
            for stop in (.2,.6,1.5,10):
                travel=np.minimum(np.maximum(0,elapsed-start),stop)
                for offset in (-120,120):
                    a=np.radians(300+offset-m.clockwise_speed_max_deg_s*travel)
                    obs=np.array(m.center)+100*np.column_stack([np.cos(a),np.sin(a)])
                    self.assertGreater(np.linalg.norm(positions-obs,axis=1).min(),55.)

    def test_six_point_curve_has_one_progress_and_bounded_speed(self):
        m=model()
        controls=np.array([[178,300],[125,283.5],[125,283.5],[25,283.5],[110,195.2],[55,155.2]])
        c=make_curve(controls,m)
        t=np.linspace(0,c.seconds,10001)
        q=c.sample(t)
        speed=np.max(np.abs(np.diff(q,axis=0)),axis=0)/(t[1]-t[0])
        self.assertTrue(np.all(speed<=c.derivative_bound()+1e-6))
        self.assertTrue(np.all(speed<=[m.push_speed_mm_s+1e-6,m.yaw_speed_deg_s+1e-6]))
        np.testing.assert_allclose(q[[0,-1]],controls[[0,-1]],atol=1e-9)
        # 控制点不是中间停靠点；时间域只有一个起点和一个终点。
        self.assertTrue(np.all(np.linalg.norm(np.diff(q,axis=0)[100:-100],axis=1)>0))


if __name__ == '__main__': unittest.main()
