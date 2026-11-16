"""真实在线入口的高位搜索时序；模拟相机/串口，不操作硬件。"""
import time
import unittest
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch
import numpy as np
from dynamic_pick_service import DynamicPickService, Geometry, packet
from dynamic_grasp import Limits
from indexed_stop_pick import IndexedStopPick
from test_dynamic_pick_service import calibration, Port, decode


class TravelRuntimeTests(unittest.TestCase):
    def test_v7_serial_entry_negotiates_full_goal(self):
        c=calibration()
        c['indexed_search']=dict(validated=True,centers_xy_mm=[[150,0],[220,60],[220,-60]])
        s=DynamicPickService(Mock(),Port(),c)
        with patch('dynamic_pick_service.LatestFrame'), patch('dynamic_pick_service.time.monotonic',return_value=10.):
            s.handle('#D,1,1,1,1000,10,0,180,0,0,7')
        with patch('dynamic_pick_service.time.monotonic',return_value=10.04):
            s.handle('#D,1,2,1,1040,10,0,180,0,0,7')
        self.assertTrue(s.indexed.full_descent)
        self.assertTrue(s.indexed.full_travel)
        self.assertEqual(decode(s.port.sent[-1])[2],7)

    def test_v7_whole_high_travel_and_v6_compatibility(self):
        from test_indexed_stop_pick import controller
        planner=controller(overview=True)
        pose=np.array([10.,0.,180.])
        legacy=planner.travel_step(pose)
        self.assertEqual(legacy[0],1)
        self.assertLessEqual(abs(legacy[1][0]-pose[0]),20.)
        planner.full_travel=True
        action,goal=planner.travel_step(pose)
        self.assertEqual(action,7)
        np.testing.assert_allclose(goal,planner.overview_pose)
        self.assertIsNone(planner.travel_step(np.array([10.,5.,180.])))
        self.assertIsNone(planner.travel_step(pose,closing=True))

    def test_queued_v5_close_ack_does_not_abort_or_repeat_close(self):
        c=calibration()
        c['indexed_search']=dict(validated=True,centers_xy_mm=[[150,0],[220,60],[220,-60]])
        s=DynamicPickService(Mock(),Port(),c)
        with patch('dynamic_pick_service.LatestFrame'), \
             patch('dynamic_pick_service.time.monotonic',return_value=10.):
            s.handle('#D,1,1,1,1000,50,35,180,0,0,5')
        s.port.sent.clear()
        s.closing=True;s.close_accepted=s.close_retried=False
        s.close_sequence=1;s.close_sent_at=10.
        s.close_packet=packet(1,1,2,(50,35,180),136,300)
        s.telemetry_clock=Mock()
        s.telemetry_clock.update.return_value=(10.125,'ok',0.)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.125):
            s.handle('#D,1,2,1,1125,50,35,180,0,0,5')
        self.assertEqual(s.port.sent,[s.close_packet])
        s.reader.snapshot.assert_not_called()
        self.assertFalse(s.close_accepted)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.134):
            s.handle('#A,1,1,ACCEPTED')
        self.assertTrue(s.close_accepted)
        self.assertEqual(s.close_accepted_at,10.134)
        s.check_close_receipt(10.250)
        self.assertEqual(s.port.sent,[s.close_packet])
        s.close_accepted=False
        with self.assertRaisesRegex(ValueError,'CLOSE NOT ACCEPTED'):
            s.check_close_receipt(10.250)

    def test_pairing_gap_does_not_cancel_a_fresh_lock_during_close(self):
        c=calibration();s=DynamicPickService(None,Port(),c)
        s.limits=Limits(**c['limits'])
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),Geometry(c),s.limits)
        s.indexed_pose=np.array([50.,18.,180.]);s.closing=True
        s.indexed.anchor=np.array([150.,0.]);s.indexed.tracking_stamp=10.
        with patch('dynamic_pick_service.time.monotonic',return_value=10.08):
            s.hold(1,2)
        self.assertEqual(s.port.sent,[])
        self.assertTrue(s.closing)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.13):
            s.hold(1,3)
        self.assertEqual(decode(s.port.sent[-1])[2],5)

    def test_direct_descent_continues_without_new_frame(self):
        c=calibration();s=DynamicPickService(None,Port(),c)
        s.limits=Limits(**c['limits'])
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),Geometry(c),s.limits)
        s.indexed.direct_grasp=True
        s.indexed.direct_grasp_z=115.
        s.indexed.tracking_stamp=10.
        s.indexed_pose=np.array([50.,22.,180.]);s.closing=False;s.last_report=10.
        s.last_goal=np.array([50.,24.,180.])
        with patch('dynamic_pick_service.time.monotonic',return_value=10.4):
            s.hold(1,135)
            s.indexed_pose[1]=31.
            s.hold(1,136)
            s.indexed_pose[1]=35.16
            s.hold(1,137)
        self.assertEqual(s.port.sent,[packet(1,135,1,(50.,32.,180.)),
                                      packet(1,136,1,(50.,35.,180.))])
        self.assertEqual(s.indexed.phase,'track_gap_hold')
        self.assertEqual(s.indexed.direct_grasp_z,115.)
        self.assertFalse(s.indexed.recovering)

    def test_direct_close_with_occluded_target_keeps_closing(self):
        c=calibration();s=DynamicPickService(None,Port(),c)
        s.limits=Limits(**c['limits'])
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),Geometry(c),s.limits)
        s.indexed.direct_grasp=True
        s.indexed.direct_grasp_z=112.
        s.indexed.tracking_stamp=9.4
        s.indexed_pose=np.array([50.,38.,180.])
        s.material=c['materials']['1']
        s.closing=s.close_accepted=True
        s.close_sent_at=s.close_accepted_at=10.
        s.last_report=10.
        s.indexed_command(1,12,s.indexed_pose,10.01,[],10.03)
        self.assertEqual(decode(s.port.sent[-1])[:3],(1,12,1))
        self.assertTrue(s.closing)
        self.assertFalse(s.indexed.recovering)
        self.assertTrue(s.direct_close_from_feedback(1,13,s.indexed_pose,10.07))
        self.assertEqual(decode(s.port.sent[-1])[:3],(1,13,4))

    def test_v6_sends_full_depth_and_keeps_it_when_frame_is_missing(self):
        c=calibration()
        c['indexed_search']=dict(validated=True,overview_enabled=False,direct_grasp=True,
            centers_xy_mm=[[150,0],[220,60],[220,-60]])
        s=DynamicPickService(Mock(),Port(),c)
        with patch('dynamic_pick_service.LatestFrame'), \
             patch('dynamic_pick_service.time.monotonic',return_value=10.) as clock:
            s.handle('#D,1,1,1,1000,50,0,180,0,0,6')
            self.assertTrue(s.indexed.full_descent)
            s.port.sent.clear()
            s.reader.snapshot.return_value=None
            s.telemetry_clock=Mock()
            s.telemetry_clock.update.side_effect=lambda tick, now: (now,'ok',0.)
            s.material['grasp_z_mm']=112.
            pose=np.array([50.,0.,180.])
            center=s.geometry.tool(pose)[:2,3]
            s.indexed_command(1,2,pose,10.01,[center],10.04)
            s.indexed_command(1,3,pose,10.05,[center],10.08)
            self.assertEqual(decode(s.port.sent[-1])[:6],(1,3,6,500,380,1800))
            clock.return_value=10.12
            s.handle('#D,1,4,1,1120,50,6,180,0,0,6')
            self.assertEqual(decode(s.port.sent[-1])[:6],(1,4,6,500,380,1800))

    def test_direct_depth_requires_recent_aligned_target_then_waits_for_ack(self):
        c=calibration()
        c['indexed_search']=dict(validated=True,overview_enabled=False,direct_grasp=True,
            centers_xy_mm=[[150,0],[220,60],[220,-60]])
        s=DynamicPickService(Mock(),Port(),c)
        with patch('dynamic_pick_service.LatestFrame'), \
             patch('dynamic_pick_service.time.monotonic',return_value=10.) as clock:
            s.handle('#D,1,1,1,1000,50,30,180,0,0,5')
            s.port.sent.clear()
            s.reader.snapshot.return_value=None
            s.telemetry_clock=Mock()
            s.telemetry_clock.update.side_effect=lambda tick, now: (now,'ok',0.)
            # No target lock: height alone must not close.
            self.assertFalse(s.direct_close_from_feedback(1,2,np.array([50.,40.,180.]),10.01))
            s.indexed.center_only=True
            s.indexed.direct_grasp_z=110.
            self.assertFalse(s.direct_close_from_feedback(1,2,np.array([50.,40.,180.]),10.01))
            s.indexed.tracking_stamp=10.02
            s.indexed.tracking_point=s.geometry.tool(np.array([50.,40.,180.]))[:2,3]
            clock.return_value=10.04
            s.handle('#D,1,2,1,1040,50,39,180,0,0,5')
            self.assertEqual(decode(s.port.sent[-1])[2],1)
            clock.return_value=10.08
            s.handle('#D,1,3,1,1080,50,40.1,180,0,0,5')
            close=s.port.sent[-1]
            self.assertEqual(decode(close)[:6],(1,3,2,500,400,1800))
            self.assertTrue(s.closing)
            clock.return_value=10.10
            s.handle('#D,1,4,1,1100,50,40.1,180,0,0,5')
            self.assertIs(s.port.sent[-1],close)
            s.handle('#A,1,3,ACCEPTED')
            clock.return_value=10.12
            s.handle('#D,1,5,1,1120,50,40.1,180,0,0,5')
            self.assertEqual(decode(s.port.sent[-1])[2],1)
            clock.return_value=10.16
            s.handle('#D,1,6,1,1160,50,40.1,180,0,0,5')
            self.assertEqual(decode(s.port.sent[-1])[:3],(1,6,4))

    def test_indexed_completion_does_not_repeat_close_time_after_ack(self):
        c=calibration();s=DynamicPickService(None,Port(),c);s.load()
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),s.geometry,s.limits)
        s.indexed.locked=0;s.indexed.anchor=np.array([150.,0.]);s.indexed.tracking_stamp=1.02
        s.closing=s.close_accepted=True;s.close_sent_at=1.;s.close_accepted_at=1.03
        s.material=c['materials']['1'];s.last_report=0.
        s.indexed_command(1,11,np.array([50.,50.,180.]),1.05,[[150.,0.]],1.075)
        self.assertEqual(decode(s.port.sent[-1])[2],4)

    def test_capture_archive_matches_sent_tracking_decision(self):
        c=calibration();s=DynamicPickService(None,Port(),c,calibration_trial=True)
        s.load();s.closing=False;s.last_report=0.;s.color=1;s.session=7
        s.material=c['materials']['1']
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),s.geometry,s.limits)
        pose=s.indexed.observers[0].copy()
        with TemporaryDirectory() as folder, patch.dict('os.environ',{'SWUST_RAW_PICK_ARCHIVE':folder}):
            s.indexed_command(7,11,pose,1.,[s.indexed.centers[0]],1.03,
                              np.zeros((480,640,3),np.uint8),pose.tolist())
            self.assertEqual(decode(s.port.sent[-1])[:3],(7,11,1))
            s.frame_archive.pending.join()
            frame=json.loads(Path(folder,'latest.json').read_text(encoding='utf8'))
            self.assertEqual((frame['session'],frame['sequence'],frame['action']),(7,11,1))
            self.assertEqual(frame['selected_uv'],frame['candidates_uv'][0])
            self.assertGreater(Path(folder,frame['frame']+'.jpg').stat().st_size,0)
            s.frame_archive.keep=1
            s.frame_archive.interval=0  # 此用例验证帧与指令一致及轮换，采样节流另测。
            s.indexed_command(7,12,pose,1.04,[s.indexed.centers[0]],1.07,
                              np.zeros((480,640,3),np.uint8),pose.tolist())
            s.frame_archive.pending.join()
            latest=json.loads(Path(folder,'latest.json').read_text(encoding='utf8'))
            self.assertEqual(latest['sequence'],12)
            self.assertFalse(Path(folder,frame['frame']+'.jpg').exists())
            s.indexed.direct_grasp=True
            s.indexed.direct_grasp_z=s.geometry.c['home_grip_z_mm']-45.
            depth=pose.copy();depth[1]=45.
            s.indexed_pose=depth.copy()
            s.last_goal=depth.copy()
            sent=len(s.port.sent)
            s.indexed_command(7,13,depth,1.08,[],1.11,
                              np.zeros((480,640,3),np.uint8),depth.tolist())
            s.frame_archive.pending.join()
            failure=json.loads(Path(folder,'latest.json').read_text(encoding='utf8'))
            self.assertEqual(failure['sequence'],13)
            self.assertIsNone(failure['action'])
            self.assertEqual(failure['candidates_uv'],[])
            self.assertIsNone(failure['selected_uv'])
            self.assertEqual(len(s.port.sent),sent)

    def test_handoff_reuses_observation_goal_only_until_deadline(self):
        c=calibration();s=DynamicPickService(None,Port(),c)
        s.limits=Limits(**c['limits'])
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=True,center_only=True,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),Geometry(c),s.limits)
        s.indexed.overview_pending=False
        s.indexed.direct_grasp=True
        s.indexed_pose=np.array([55.,0.,180.]);s.closing=False
        s.indexed_handoff_goal=np.array([90.,0.,185.])
        s.indexed_handoff_deadline=10.8
        s.indexed.locked=0
        s.indexed.reacquire_started=10.1
        s.material=c['materials']['1'];s.last_report=10.
        s.indexed_command(1,12,s.indexed_pose,10.45,[],10.50)
        self.assertEqual(s.port.sent,[packet(1,12,7,(90.,0.,185.))])
        self.assertFalse(s.indexed.center_loss_stopped)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.81):
            s.hold(1,13)
        self.assertEqual(decode(s.port.sent[-1])[2],0)

    def test_frame_wait_keeps_finite_high_goal_and_target_lock(self):
        c=calibration();s=DynamicPickService(None,Port(),c)
        s.limits=Limits(**c['limits'])
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),Geometry(c),s.limits)
        s.indexed_pose=np.array([60.,.01,180.]);s.closing=False
        s.last_goal=np.array([70.,0.,180.]);s.indexed_goal_stamp=10.
        s.indexed.tracking_point=np.array([170.,0.]);s.indexed.tracking_stamp=10.
        s.indexed.locked=0
        with patch('dynamic_pick_service.time.monotonic',return_value=10.01):
            s.hold(1,2)
        self.assertEqual(s.port.sent,[])  # 不发送急停或反向追旧反馈。
        self.assertIsNotNone(s.indexed.tracking_point)
        with patch('dynamic_pick_service.time.monotonic',return_value=10.+s.limits.max_frame_age+.01):
            s.hold(1,3)
        self.assertEqual(decode(s.port.sent[-1])[2],0)
        self.assertIsNone(s.indexed.tracking_point)

    def test_frame_wait_does_not_continue_descent(self):
        c=calibration();s=DynamicPickService(None,Port(),c)
        s.limits=Limits(**c['limits'])
        s.indexed=IndexedStopPick(dict(validated=True,overview_enabled=False,
            centers_xy_mm=[[150,0],[220,60],[220,-60]]),Geometry(c),s.limits)
        s.indexed_pose=np.array([60.,10.,180.]);s.closing=False
        s.last_goal=np.array([70.,14.,180.]);s.indexed_goal_stamp=10.
        with patch('dynamic_pick_service.time.monotonic',return_value=10.01):s.hold(1,2)
        self.assertEqual(decode(s.port.sent[-1])[2],5)

    def test_overview_to_observer_skips_detector_until_arrival(self):
        c=calibration()
        c['indexed_search']=dict(validated=True,centers_xy_mm=[[150,0],[220,60],[220,-60]])
        planner=IndexedStopPick(c['indexed_search'],Geometry(c),Limits(**c['limits']))
        pose=planner.overview_pose.copy()
        class Frames:
            def __init__(self,*args): pass
            def snapshot(self,before=None): return before-.005,np.zeros((480,640,3),np.uint8)
            def close(self): pass
        service=DynamicPickService(Mock(),Port(),c)
        moving=0;selected=False
        with patch('dynamic_pick_service.LatestFrame',Frames), \
             patch('dynamic_pick_service.coarse_color_stops',return_value={'1':[planner.centers[0]]}), \
             patch('dynamic_inference.InferenceBackend.detect',return_value=[]) as detector:
            for index in range(20):
                at_goal=np.max(np.abs(pose-planner.observers[0])/[2.,1.,.8])<=1
                before=detector.call_count
                with patch('dynamic_pick_service.time.monotonic',return_value=10+index*.043):
                    service.handle('#D,1,%d,1,%d,%.5f,%.5f,%.5f,0,0,5' %
                                   (index+1,1000+index*43,*pose))
                reply=decode(service.port.sent[-1])
                if selected and not at_goal:
                    self.assertEqual(detector.call_count,before)
                    self.assertEqual(reply[2],1)
                    self.assertEqual(reply[4],0)
                    moving+=1
                if getattr(service,'indexed',None) is not None and not service.indexed.overview_pending:
                    selected=True
                if reply[2]==1: pose=np.array(reply[3:6])/10.
                if selected and at_goal and detector.call_count: break
            self.assertGreater(moving,0)
            self.assertGreater(detector.call_count,0)
            self.assertNotIn(2,[decode(p)[2] for p in service.port.sent])
