"""用随动相机合成观测验证坐标转换、过期保护与抓取动作顺序。"""
import unittest
import numpy as np
from dynamic_grasp import Limits,Tracker,DynamicGrasp,Phase,pixel_to_base
from arm_pose_history import ArmPoseHistory

LIMITS=Limits(.15,.4,500,20,2,10,.04,.06,10,50,30,100,10,1)

class Arm:
    calibrated=True;tracking_supported=True;safe_z=100;transfer_pose=(1,2,3)
    def __init__(self):
        self.calls=[];self.command=None;self.z=20.;self.xy=[0,0];self.velocity=[0,0]
        self.allow_corridor=True;self.track_z=None
    def reachable(self,xy,z):return abs(xy[0])<1000
    def corridor_clear(self,feedback,xy,z):return self.allow_corridor
    def track(self,xy,z,velocity,expires):
        self.calls.append('track');self.track_z=z
        self.xy=list(xy);self.z=z;self.velocity=list(velocity)
    def hold(self):self.calls.append('hold')
    def close(self,command_id):self.calls.append('close');self.command=command_id
    def raise_clear(self,z,command_id):self.calls.append('lift');self.command=command_id;self.z=z
    def transfer(self,p,command_id):self.calls.append('transfer');self.command=command_id
    def release(self,command_id):self.calls.append('release');self.command=command_id
    def feedback(self,t):return dict(stamp=t,xy=self.xy,velocity=self.velocity,z=self.z,completed_id=self.command)

class Tests(unittest.TestCase):
    def test_exposure_uses_historical_pose_and_keeps_estimated_yaw_label(self):
        h=ArmPoseHistory(.1)
        h.append(1,10,20,50);h.append(1.08,18,24,90)
        pose=h.at(1.04)
        self.assertAlmostEqual(pose['push_mm'],14)
        self.assertAlmostEqual(pose['yaw_deg'],70)
        self.assertEqual(pose['yaw_source'],'pwm_estimated')
        with self.assertRaises(ValueError):h.at(1.2)

    def test_missing_pose_interval_rejected(self):
        h=ArmPoseHistory(.1);h.append(1,0,0,0);h.append(2,0,0,0)
        with self.assertRaises(ValueError):h.at(1.5)

    def test_camera_motion_does_not_become_target_motion(self):
        k=np.array([[500,0,320],[0,500,240],[0,0,1.]])
        for x,y,h in [(0,0,200),(30,20,160),(-20,30,250)]:
            t=np.diag([1.,-1.,-1.,1.]);t[:3,3]=[x,y,h]
            p=np.array([80.,40.,0.]);cam=t[:3,:3].T@(p-t[:3,3]);uv=k@cam;uv=uv[:2]/uv[2]
            np.testing.assert_allclose(pixel_to_base(uv,k,t,0),p,atol=1e-8)

    def test_target_prediction_and_duplicate_frames(self):
        t=Tracker(LIMITS)
        for i in range(4):t.observe('red',i*.02,[i*2,0],i*.02)
        np.testing.assert_allclose(t.predict(.12),[12,0])
        self.assertFalse(t.observe('red',.06,[6,0],.07))
        self.assertEqual(t.count,4)
        with self.assertRaises(ValueError):t.predict(1)

    def test_loss_stops_without_releasing(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(4):g.tick(i*.02,a.feedback(i*.02),('red',i*.02,[0,0]))
        g.tick(.5,a.feedback(.5))
        self.assertEqual(g.phase,Phase.ABORT);self.assertNotIn('release',a.calls)

    def test_order_and_confirmed_grasp(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(100):g.tick(i*.02,a.feedback(i*.02),('red',i*.02,[0,0]))
        self.assertEqual(g.phase,Phase.DONE)
        self.assertEqual([x for x in a.calls if x not in ('track','hold')],['close','lift','transfer','release'])

    def test_duplicate_frame_is_ignored(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(4):g.tick(i*.02,a.feedback(i*.02),('red',i*.02,[0,0]))
        g.tick(.07,a.feedback(.07),('red',.06,[0,0]))
        self.assertNotEqual(g.phase,Phase.ABORT)

    def test_previous_completion_cannot_release(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        g._issue(Phase.LIFT,0,a.raise_clear,50)
        for i in range(1,10):
            fb=a.feedback(i*.02);fb['completed_id']='old-command'
            g.tick(i*.02,fb)
        self.assertEqual(g.phase,Phase.LIFT);self.assertNotIn('release',a.calls)

    def test_stale_feedback_aborts(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        g.tick(.2,a.feedback(0))
        self.assertEqual(g.phase,Phase.ABORT)

    def test_forward_and_down_start_together(self):
        a=Arm();a.xy=[-15,0];g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(3):g.tick(i*.02,a.feedback(i*.02),('red',i*.02,[0,0]))
        self.assertLess(a.track_z,20)
        self.assertGreaterEqual(a.track_z,10)
        self.assertEqual(a.xy,[0,0])
        self.assertNotIn('close',a.calls)

    def test_loss_of_alignment_cancels_descent(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(4):g.tick(i*.02,a.feedback(i*.02),('red',i*.02,[0,0]))
        fb=a.feedback(.08);fb['xy']=[100,0];height=fb['z']
        g.tick(.08,fb,('red',.08,[0,0]))
        self.assertIn('hold',a.calls);self.assertEqual(a.track_z,height)

    def test_blocked_corridor_does_not_descend(self):
        a=Arm();a.allow_corridor=False;g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(4):g.tick(i*.02,a.feedback(i*.02),('red',i*.02,[0,0]))
        self.assertIsNone(a.track_z);self.assertIn('hold',a.calls)

    def test_moving_target_can_be_captured(self):
        a=Arm();g=DynamicGrasp(LIMITS,a);g.start(0,0)
        for i in range(100):
            t=i*.02;fb=a.feedback(t);fb['xy']=[100*t,0];fb['velocity']=[100,0]
            g.tick(t,fb,('red',t,[100*t,0]))
        self.assertEqual(g.phase,Phase.DONE)

    def test_calibration_gate(self):
        a=Arm();a.calibrated=False
        with self.assertRaises(ValueError):DynamicGrasp(LIMITS,a).start(0,0)

    def test_turntable_stop_cancels_velocity_prediction(self):
        t=Tracker(LIMITS)
        for i in range(4):t.observe('red',i*.02,[i*2,0],i*.02)
        t.observe('red',.08,[6,0],.08)
        t.observe('red',.10,[6,0],.10)
        self.assertTrue(t.stopped)
        np.testing.assert_allclose(t.predict(.2),[6,0])

if __name__=='__main__':unittest.main()
