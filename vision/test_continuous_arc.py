"""圆弧主动搜索和非阻塞闭爪的本地回归，不访问硬件。"""
import unittest
from unittest.mock import Mock, patch
import numpy as np
from dynamic_capture_lane import CaptureLane
from dynamic_pick_service import DynamicPickService, Geometry
from dynamic_grasp import Tracker
from test_dynamic_pick_service import calibration, Port, decode


class ContinuousTests(unittest.TestCase):
    def service(self):
        c=calibration();c['continuous_follow']=True
        s=DynamicPickService(None,Port(),c);s.load()
        s.material=c['materials']['1'];s.color=1
        s.last_pose=None;s.stable_since=None;s.closing=False
        s.tracker=Tracker(s.limits)
        for t in (1.,1.04,1.08):s.tracker.observe('1',t,[160.,0],t)
        return s

    def test_close_without_stability_wait(self):
        s=self.service()
        with patch('dynamic_pick_service.time.monotonic',return_value=1.08):
            s.command(1,4,np.array([60.,50.,180.]),1.08,1.08)
        self.assertEqual(decode(s.port.sent[-1])[2],2)

    def test_occlusion_prediction_expires_without_refresh(self):
        s=self.service();s.reader=Mock();s.reader.snapshot.return_value=None
        s.history=Mock();s.close_sent_at=1.08;s.close_grasp_z=100
        s.limits.close_seconds=.25
        with patch('dynamic_pick_service.time.monotonic',return_value=1.12):
            s.closing_follow(1,5,np.array([60.,50.,180.]),1.12)
        self.assertEqual(decode(s.port.sent[-1])[2],1)
        self.assertEqual(s.tracker.stamp,1.08)
        with patch('dynamic_pick_service.time.monotonic',return_value=1.22), self.assertRaisesRegex(ValueError,'TARGET LOST'):
            s.closing_follow(1,6,np.array([60.,50.,180.]),1.22)

    def test_intercept_includes_rotary_travel_time(self):
        s=self.service();s.tracker=Mock()
        s.tracker.predict.side_effect=lambda t:np.array([160.,20*(t-1)])
        s.intercept_xy(np.array([60.,50.,170.]),1.08)
        self.assertGreater(s.tracker.predict.call_args[0][0],1.08+.01+.02)

    def test_cached_maps_preserve_pixels(self):
        import cv2
        g=Geometry(calibration())
        frame=np.random.default_rng(1).integers(0,256,(480,640,3),dtype=np.uint8)
        reference=cv2.undistort(frame,g.k,g.distortion)
        actual=g.undistort(frame);maps=g._undistort_maps
        np.testing.assert_array_equal(actual,reference)
        g.undistort(frame)
        self.assertIs(g._undistort_maps,maps)

    def test_color_only_selects_roi_not_grasp_center(self):
        import cv2
        from material_circle_fast import target_circles
        frame=np.zeros((400,600,3),np.uint8)
        frame[170:230,270:330]=(0,0,255)
        visited=[]
        def mask(hsv,color,group):
            return cv2.inRange(hsv,np.array([0,150,100]),np.array([10,255,255]))
        def reject(crop,*args,**kwargs):
            visited.append(crop.shape)
            return []  # 颜色块并不是通过圆顶验收的物料。
        self.assertEqual(target_circles(frame,'1',reject,mask,36),[])
        self.assertEqual(len(visited),1)
        self.assertLess(visited[0][0]*visited[0][1],400*600)

    def test_arc_radius_and_feedback_progress(self):
        g=Geometry(calibration())
        c=dict(validated=True,wait_pose=[60,0,180],safe_lift_mm=0,
            capture_xy_box=[[120,200],[-50,50]],loss_seconds=.16,
            search_arc=dict(center_xy_mm=[180,0],radius_mm=20,start_deg=135,end_deg=225,speed_deg_s=60))
        lane=CaptureLane(c,g)
        pose=lane.arc_pose(135)
        lane.step(pose,1)
        goal=lane.step(pose,1.04)
        self.assertGreater(lane.arc_angle,135)
        xy=g.tool(goal)[:2,3]
        self.assertAlmostEqual(np.linalg.norm(xy-[180,0]),20)
        angle=lane.arc_angle
        lane.step([40,0,180],1.08)
        self.assertEqual(lane.arc_angle,angle)
        for i in range(300):
            goal=lane.step(goal,1.12+i*.04)
            self.assertTrue(135<=lane.arc_angle<=225)
        lane.recover('lost')
        self.assertEqual(lane.arc_angle,135)


if __name__=='__main__':unittest.main()
