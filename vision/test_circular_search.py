"""圆周搜索真实控制入口回归，使用假姿态及目标点。"""
import unittest
import numpy as np
from test_indexed_stop_pick import controller


class CircularSearchTests(unittest.TestCase):
    def test_empty_overview_starts_circle_and_keeps_reading_frames(self):
        x=controller(overview=True)
        x.circular_search=True
        pose=x.overview_pose.copy()
        x.overview_step(pose,1.,[],{})
        action,goal=x.overview_step(pose,1.5,[],{})
        self.assertEqual(x.phase,'circle_search')
        self.assertIsNone(x.travel_step(goal))
        previous=x.scan_angle
        for i in range(1,101):
            action,goal=x.step(goal,1.5+i*.04,[],1.5+i*.04,dict(grasp_z_mm=100))
            self.assertEqual(x.phase,'circle_search')
            self.assertTrue(np.isfinite(goal).all())
        self.assertAlmostEqual(previous-x.scan_angle,np.radians(80))

    def test_off_slot_target_leaves_search_immediately(self):
        x=controller(overview=True)
        x.circular_search=True
        pose=x.overview_pose.copy()
        point=x.disk_center+np.array([0.,45.])
        action,goal=x.overview_step(pose,1.,[point],{})
        self.assertEqual(x.phase,'overview_target')
        self.assertFalse(x.overview_pending)
        self.assertIsNone(x.travel_step(goal))
        self.assertLess(np.linalg.norm(x.g.tool(goal)[:2,3]-point),
                        np.linalg.norm(x.g.tool(pose)[:2,3]-point))

    def test_camera_gap_does_not_jump_a_large_arc(self):
        x=controller()
        x.circular_search=True
        pose=x.overview_pose.copy()
        x.circle_search(pose,1.)
        angle=x.scan_angle
        x.circle_search(pose,20.)
        self.assertAlmostEqual(angle-x.scan_angle,np.radians(2))


class CenterSearchTests(unittest.TestCase):
    def test_empty_center_observes_then_searches_high_and_accepts_actual_target(self):
        planner = controller(overview=True)
        planner.center_only = True
        pose = planner.overview_pose.copy()
        for stamp in (1., 1.5):
            action, goal = planner.overview_step(pose, stamp, [], {})
            self.assertEqual(action, 1)
            np.testing.assert_allclose(goal, pose)
            self.assertTrue(planner.overview_pending)
        action, goal = planner.overview_step(pose, 3., [], {})
        self.assertEqual(action, 1)
        self.assertEqual(planner.phase, 'center_probe')
        self.assertAlmostEqual(goal[1], planner.safe)
        self.assertIsNone(planner.tracking_point)
        point = planner.disk_center + np.array([0., 45.])
        # 近处真实检测交给正常追踪入口，不能把搜索停位当成真实物块。
        planner.step(goal, 3.1, [point], 3.1, dict(grasp_z_mm=100))
        self.assertFalse(planner.overview_pending)
        self.assertIsNone(planner.center_probe_goal)

    def test_lost_target_returns_to_center_without_selecting_a_slot(self):
        planner = controller(overview=True)
        planner.center_only = True
        planner.overview_pending = False
        planner.locked = planner.index
        planner.reacquire_started = 1.
        old_index = planner.index
        pose = planner.observers[old_index].copy()
        _, goal = planner.step(pose, 2., [], 2., dict(grasp_z_mm=100))
        self.assertEqual(planner.phase, 'overview_move')
        self.assertTrue(planner.overview_pending)
        self.assertEqual(planner.index, old_index)
        np.testing.assert_allclose(goal, planner.bounded(pose, planner.overview_pose))

    def test_first_move_uses_measured_pose_and_one_miss_does_not_reverse_it(self):
        planner = controller(overview=True)
        planner.center_only = planner.full_travel = True
        pose = planner.overview_pose.copy()
        point = planner.disk_center + np.array([40., 30.])
        action, goal = planner.overview_step(pose, 1., [point], {})
        self.assertEqual(action, 7)
        np.testing.assert_allclose(planner.g.tool(goal)[:2, 3], point)
        halfway = (pose + goal) / 2
        material = dict(grasp_z_mm=100)
        self.assertIsNone(planner.step(halfway, 1.1, [], 1.1, material))
        self.assertEqual(planner.phase, 'target_missing_hold')
        self.assertEqual(planner.step(halfway, 1.34, [], 1.34, material)[0],0)
        self.assertIsNone(planner.step(halfway, 1.4, [], 1.4, material))
        self.assertFalse(planner.overview_pending)

    def test_repeated_color_hint_only_probes_high_and_is_not_retried(self):
        planner = controller(overview=True)
        planner.center_only = planner.full_travel = planner.direct_grasp = True
        pose = planner.overview_pose.copy()
        point = planner.disk_center + np.array([40., 30.])
        material = dict(grasp_z_mm=100)
        self.assertEqual(planner.step(pose,1.,[],1.,material,overview_hint=point)[0],1)
        action, goal = planner.step(pose,1.1,[],1.1,material,overview_hint=point)
        self.assertEqual(action,7)
        self.assertEqual(planner.phase,'center_probe')
        self.assertIsNone(planner.tracking_point)
        self.assertEqual(planner.step(goal,1.2,[],1.2,material)[0],7)
        self.assertEqual(planner.step(goal,2.5,[],2.5,material)[0],1)
        self.assertTrue(planner.overview_pending)
        for stamp in (2.6, 2.7):
            action, goal = planner.step(pose,stamp,[],stamp,material,overview_hint=point)
            self.assertEqual(action,1)
            np.testing.assert_allclose(goal,pose)

    def test_center_reacquire_allows_disk_motion_but_rejects_large_jump(self):
        planner = controller(overview=True)
        planner.center_only = True
        point = planner.centers[0].copy()
        self.assertIsNone(planner.confirm_local_candidate([point],1.))
        shifted = point + np.array([5.,0.])
        np.testing.assert_allclose(planner.confirm_local_candidate([shifted],1.09),shifted)
        self.assertIsNone(planner.confirm_local_candidate([point+np.array([28.,0.])],1.10))
