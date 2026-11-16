import unittest
import numpy as np
from pick_cadence import PickCadence

class CadenceTests(unittest.TestCase):
 def make(self):return PickCadence(dict(enabled=True,move_seconds=4,dwell_seconds=4,pick_budget_seconds=1.5,margin_seconds=.3))
 def test_unknown_static_never_assumes_full_window(self):
  c=self.make()
  for i in range(30):c.observe(i*.1,[100,0]);self.assertFalse(c.can_pick(i*.1))
 def test_move_stop_budget_duplicate_restart(self):
  c=self.make()
  for i in range(10):c.observe(i*.1,[100,i*3])
  for i in range(10,16):c.observe(i*.1,[100,27])
  self.assertTrue(c.can_pick(1.5));start=c.stop_start
  c.observe(1.5,[100,27]);self.assertEqual(start,c.stop_start)
  for i in range(16,45):c.observe(i*.1,[100,27])
  self.assertFalse(c.can_pick(4.4));self.assertEqual(start,c.stop_start)
  c.observe(4.5,[100,40]);self.assertFalse(c.can_pick(4.5))
 def test_stale_and_gap(self):
  c=self.make()
  for i in range(8):c.observe(i*.1,[0,i*5])
  for i in range(8,15):c.observe(i*.1,[0,35])
  self.assertTrue(c.can_pick(1.4));self.assertFalse(c.can_pick(2.1))
  c.observe(2.2,[0,35]);self.assertFalse(c.can_pick(2.2))
 def test_clockwise_prediction(self):
  c=self.make();c.moving=True
  centers=np.array([[100.,0],[-50,86.6025],[-50,-86.6025]])
  self.assertEqual(c.next_stop([50,86.6],[0,0],centers),0)
  self.assertEqual(c.next_stop([-100,0],[0,0],centers),1)
  self.assertEqual(c.next_stop([50,-86.6],[0,0],centers),2)
 def test_actual_controller_waits_then_descends(self):
  from test_indexed_stop_pick import controller
  x=controller(frame_age=.3);x.direct_grasp=True;x.center_only=True;x.full_descent=True;x.cadence=self.make()
  p=np.array([150.,0]);q=x.g.inverse(p,x.g.c['home_grip_z_mm'],180)
  actions=[]
  for i in range(25):
   t=i*.1;point=p+np.array([0,max(0,10-i)*2.])
   action,goal=x.step(q,t,[point],t,dict(grasp_z_mm=100));actions.append(action)
   if i<10:self.assertEqual(goal[1],x.safe)
  self.assertNotIn(6,actions[:10]);self.assertIn(6,actions[12:])
  start=x.cadence.stop_start
  payload=x.cadence.wire_window(2.4)
  self.assertEqual(payload>>8,15)
  self.assertLessEqual((payload&255)/10,x.cadence.remaining(2.4))
  self.assertEqual(x.cadence.stop_start,start)
 def test_slow_frames_can_confirm_stop(self):
  for dt in (.18,.20,.30,.45):
   c=self.make()
   for i in range(8):c.observe(i*dt,[100,i*5])
   for i in range(8,12):c.observe(i*dt,[100,35])
   self.assertIsNotNone(c.stop_start,dt)
   self.assertTrue(c.can_pick(11*dt),dt)
 def test_overview_collects_motion_before_leaving(self):
  from test_indexed_stop_pick import controller
  x=controller(overview=True,frame_age=.3);x.center_only=True;x.direct_grasp=True;x.cadence=self.make()
  q=x.overview_pose.copy();p=x.centers[0].copy()
  x.overview_step(q,0.,[p],None)
  self.assertTrue(x.overview_pending)
  x.overview_step(q,.2,[p+[0,5]],None)
  self.assertTrue(x.overview_pending)
  x.overview_step(q,.4,[p+[0,10]],None)
  self.assertFalse(x.overview_pending)
  self.assertTrue(x.cadence.moving)
 def test_predicted_stop_survives_missing_frames_then_times_out(self):
  from test_indexed_stop_pick import controller
  x=controller(overview=True,frame_age=.3);x.center_only=True;x.direct_grasp=True;x.cadence=self.make()
  q=x.overview_pose.copy();p=x.centers[0].copy()
  for i in range(3):_,goal=x.overview_step(q,i*.2,[p+[0,i*5]],None)
  q=goal.copy()
  for i in range(5,25):
   action,goal=x.step(q,i*.2,[],i*.2,dict(grasp_z_mm=100))
   self.assertFalse(x.overview_pending)
   self.assertEqual(goal[1],x.safe)
   q=goal.copy()
  # 等待预算有界；目标始终未到，最后才返回总览。
  x.step(q,10.,[],10.,dict(grasp_z_mm=100))
  self.assertTrue(x.overview_pending)
 def test_waiting_target_arrives_and_descends_at_slow_rate(self):
  from test_indexed_stop_pick import controller
  x=controller(frame_age=.3);x.direct_grasp=True;x.center_only=True;x.full_descent=True;x.cadence=self.make()
  p=x.centers[0].copy();q=x.g.inverse(p,x.g.c['home_grip_z_mm'],180)
  x.lock_cadence_wait(0,0.)
  deadline=x.cadence_wait_deadline
  for i in range(5):
   a,q=x.step(q,i*.2,[],i*.2,dict(grasp_z_mm=100))
   self.assertEqual(q[1],x.safe)
   self.assertEqual(x.cadence_wait_deadline,deadline)
  actions=[]
  for i in range(5,17):
   point=p+[0,max(0,9-i)*4.]
   a,goal=x.step(q,i*.2,[point],i*.2,dict(grasp_z_mm=100))
   actions.append(a);q=goal
   if a==6:break
  self.assertIn(6,actions)
 def test_slow_continuous_motion_never_reports_stop(self):
  for dt in (.18,.2,.3,.45):
   c=self.make()
   for i in range(30):
    c.observe(i*dt,[100,i*dt*30])
    self.assertFalse(c.can_pick(i*dt))
 def test_duplicate_and_gap_do_not_supply_stop_evidence(self):
  c=self.make()
  c.observe(0.,[0,0]);c.observe(.2,[0,5])
  for _ in range(10):c.observe(.2,[0,5])
  self.assertEqual(len(c.samples),2)
  c.observe(.9,[0,5])
  self.assertEqual(len(c.samples),1)
  self.assertFalse(c.can_pick(.9))
 def test_unknown_window_still_corrects_real_center_at_high_pose(self):
  from test_indexed_stop_pick import controller
  x=controller(frame_age=.3);x.direct_grasp=True;x.center_only=True;x.cadence=self.make()
  p=x.centers[0]+[8.,4.]
  q=x.g.inverse(x.centers[0],x.g.c['home_grip_z_mm'],180)
  initial=np.linalg.norm(x.g.tool(q)[:2,3]-p)
  for i in range(20):
   a,q=x.step(q,i*.2,[p],i*.2,dict(grasp_z_mm=100))
   self.assertEqual(a,1)
   self.assertEqual(q[1],x.safe)
  self.assertLess(np.linalg.norm(x.g.tool(q)[:2,3]-p),initial*.5)
  self.assertIsNone(x.cadence.stop_start)
 def test_moving_gate_does_not_pull_alignment_back_to_nominal(self):
  from test_indexed_stop_pick import controller
  x=controller(frame_age=.3);x.direct_grasp=True;x.center_only=True;x.cadence=self.make()
  p=x.centers[0]+[8.,4.]
  q=x.g.inverse(x.centers[0],x.g.c['home_grip_z_mm'],180)
  x.cadence.can_pick=lambda now:False
  x.cadence.observe=lambda stamp,point:None
  x.cadence.moving=True
  initial=np.linalg.norm(x.g.tool(q)[:2,3]-p)
  for i in range(20):
   a,q=x.step(q,i*.2,[p],i*.2,dict(grasp_z_mm=100))
   self.assertEqual(a,1)
   self.assertEqual(q[1],x.safe)
   self.assertIsNone(x.cadence_wait_index)
  self.assertLess(np.linalg.norm(x.g.tool(q)[:2,3]-p),initial*.5)
 def test_actual_geometry_forward_inverse_round_trip(self):
  import json
  from pathlib import Path
  from dynamic_pick_service import Geometry
  # Jetson发布目录为平铺布局，本地则从工程输出目录读取同一份配置。
  config_path=Path(__file__).resolve().parent/'dynamic_pick_calibration.trial.json'
  if not config_path.exists():
   config_path=Path(__file__).resolve().parents[1]/'output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json'
  config=json.loads(config_path.read_text(encoding='utf8'))
  g=Geometry(config)
  for push in (0.,45.,118.8,169.72,200.):
   for lift in (0.,38.,45.):
    for yaw in (155.2,262.9,283.5,300.5):
     q=np.array([push,lift,yaw]);point=g.tool(q)[:3,3]
     np.testing.assert_allclose(g.inverse(point[:2],point[2],yaw),q,atol=1e-8)
 def test_two_second_motion_four_second_dwell(self):
  c=PickCadence(dict(enabled=True,move_seconds=2,dwell_seconds=4,pick_budget_seconds=1.5,margin_seconds=.3))
  for i in range(120):
   t=i*.1;local=t%6;angle=np.radians(-int(t//6)*120-min(local,2)*60)
   c.observe(t,100*np.array([np.cos(angle),np.sin(angle)]))
   if local<2:self.assertFalse(c.can_pick(t))
   if 2.6<local<3.5:self.assertTrue(c.can_pick(t))
 def test_invalid(self):
  with self.assertRaises(ValueError):PickCadence(dict(dwell_seconds=1,pick_budget_seconds=2))
 def test_full_cycles(self):
  for phase in (0,120,240):
   c=self.make()
   for i in range(240):
    t=i*.05;local=t%8;turn=int(t//8)*120+min(local,4)*30
    angle=np.radians(phase-turn);c.observe(t,100*np.array([np.cos(angle),np.sin(angle)]))
    if local<4:self.assertFalse(c.can_pick(t))
    if 4.5<local<5.5:self.assertTrue(c.can_pick(t))
if __name__=='__main__':unittest.main()
