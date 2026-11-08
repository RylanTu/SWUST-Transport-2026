import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
import station_motion_bridge as m
import vision_qr as qr
from dual_camera_model import grip_feature
import cv2

class RecoveryTests(unittest.TestCase):
 def bridge(self,clock):
  b=m.StationMotionBridge.__new__(m.StationMotionBridge);b.config={};b.last=None;b.previous=None
  class Camera:
   seq=0
   def fresh(self,minimum,timeout=3,stamped=False):
    self.seq=minimum+1
    return None,self.seq,clock[0]
  b.camera=Camera();return b
 def result(self):return dict(u=100,v=100,line_angle_deg=0,reference=dict(u=100,v=100,line_angle_deg=0))
 def test_late_reply_never_returns_success(self):
  clock=[0.];b=self.bridge(clock)
  def infer(*args,**kw):clock[0]+=2.9;return self.result()
  b.infer=infer
  with patch.object(m.time,'monotonic',side_effect=lambda:clock[0]),patch.object(m.time,'sleep'):
   with self.assertRaisesRegex(ValueError,'TIMEOUT'):b.position()
  self.assertIsNone(b.last)
 def test_disconnect_then_recover_requires_three_new_results(self):
  clock=[0.];b=self.bridge(clock);calls=[]
  def infer(*args,**kw):
   calls.append(1);clock[0]+=.1
   if len(calls)==1:raise ConnectionResetError('offline')
   return self.result()
  b.infer=infer
  with patch.object(m.time,'monotonic',side_effect=lambda:clock[0]),patch.object(m.time,'sleep'):
   self.assertEqual(b.position()['u'],100)
  self.assertEqual(len(calls),4)
 def test_cancel_during_decode_cannot_publish(self):
  scanner=qr.MovingTaskScanner();scanner.frames.append((time.monotonic(), object()))
  def decode(frame):scanner.close();return {'value':'123+123'}
  with patch.object(qr,'read_moving_task_qr',side_effect=decode),patch.object(qr,'task_valid',return_value=True),patch.object(qr,'archive_result'):
   scanner._decode()
  self.assertIsNone(scanner.snapshot()[0])
 def test_far_colour_cannot_be_calibration_anchor(self):
  f=np.full((1080,1920,3),255,np.uint8);cv2.circle(f,(500,500),40,(0,0,200),-1)
  self.assertIsNone(grip_feature(f,'1',(960,540)))
 def test_bad_response_request_id_is_rejected(self):
  b=m.StationMotionBridge.__new__(m.StationMotionBridge);b.config=dict(worker_url='http://local',token='test');b.last=b.previous=None
  class Response:
   headers={'X-Request-ID':'old'}
   def __enter__(self):return self
   def __exit__(self,*args):pass
  with patch.object(m,'urlopen',return_value=Response()):
   with self.assertRaisesRegex(ValueError,'REQUEST MISMATCH'):b.infer(np.zeros((1080,1920,3),np.uint8))
if __name__=='__main__':unittest.main()
