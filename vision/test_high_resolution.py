"""Capture geometry and immediate task response regressions."""
import unittest
from unittest.mock import Mock,patch
from types import ModuleType,SimpleNamespace
import cv2,numpy as np
import recognition as r

class HighResolutionTests(unittest.TestCase):
 def test_full_view_first_target_is_upper_red_and_failure_is_bounded(self):
  import ast,time
  from pathlib import Path
  from collections import defaultdict
  tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
  nodes=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in ('classify_hsv_roi','run_wukuaiyuanxin_1')]
  frame=np.full((480,640,3),180,np.uint8)
  cv2.circle(frame,(412,149),37,(0,0,230),-1)
  cv2.circle(frame,(226,428),45,(230,0,0),-1)
  capture=Mock();capture.isOpened.return_value=True
  read=Mock(side_effect=lambda *args:frame.copy());send=Mock()
  scope=dict(time=time,RecognitionError=r.RecognitionError,cv2=cv2,np=np,cap=capture,apply_camera_controls=Mock(),read_raw_frame=read,send_data=send,defaultdict=defaultdict,COLOR_CALIBRATION=r.COLOR_CALIBRATION,color_mask=r.color_mask,material_top_circles=r.material_top_circles)
  exec(compile(ast.Module(body=nodes,type_ignores=[]),'full-view-test','exec'),scope)
  self.assertEqual(scope['run_wukuaiyuanxin_1'](),'1')
  self.assertEqual(read.call_count,6)
  self.assertEqual(send.call_count,1)
  self.assertAlmostEqual(int(send.call_args.args[0][:4]),412,delta=2)
  scope['time']=SimpleNamespace(monotonic=Mock(side_effect=[0,4]))
  with self.assertRaisesRegex(r.RecognitionError,'RAW TIMEOUT'):scope['run_wukuaiyuanxin_1']()
  self.assertEqual(send.call_count,1)
 def test_task3_recognizes_large_top_without_sending_order(self):
  import ast
  from pathlib import Path
  from collections import defaultdict
  tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
  nodes=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in
         ('classify_hsv_roi','run_wukuaiyuanxin_2')]
  frame=np.full((480,640,3),180,np.uint8)
  cv2.circle(frame,(406,236),37,(0,0,230),-1)
  capture=Mock();capture.isOpened.return_value=True
  read=Mock(side_effect=lambda *args:frame.copy())
  send=Mock()
  scope=dict(cv2=cv2,np=np,cap=capture,apply_camera_controls=Mock(),
             read_raw_frame=read,send_data=send,defaultdict=defaultdict,
             COLOR_CALIBRATION=r.COLOR_CALIBRATION,color_mask=r.color_mask)
  exec(compile(ast.Module(body=nodes,type_ignores=[]),'task3-test','exec'),scope)
  self.assertEqual(scope['run_wukuaiyuanxin_2'](),'1')
  self.assertEqual(read.call_count,15)
  send.assert_not_called()

 def test_usb_1080p_and_csi_full_sensor(self):
  with patch.object(r.os,'name','posix'),patch.object(cv2,'VideoCapture') as opened:
   r.open_camera('/dev/video1',group=None)
   source,backend=opened.call_args.args
   self.assertIn('image/jpeg',source);self.assertIn('width=(int)1920',source)
   self.assertIn('height=(int)1080',source);self.assertEqual(backend,cv2.CAP_GSTREAMER)
   r.open_camera('csi:0',group=None,size=(640,480))
   source,backend=opened.call_args.args
   self.assertIn('width=(int)3264, height=(int)2464',source)
   self.assertIn('sensor-mode=0',source)
   self.assertNotIn('width=(int)640',source)
   with patch.dict(r.os.environ,{'SWUST_COLOR_CAMERA_RING':'csi:0'}):
    r.open_camera('/dev/video0',group='ring',size=(640,480))
   source,backend=opened.call_args.args
   self.assertIn('sensor-mode=0',source)
   self.assertIn('width=(int)3264, height=(int)2464',source)
   self.assertEqual(backend,cv2.CAP_GSTREAMER)
 def test_ring_view_uses_center_of_full_sensor(self):
  frame=np.zeros((2464,3264),np.uint8)
  frame[692+519,672+955]=255
  fine=r.station_view(frame,True)
  self.assertEqual(fine.shape,(1080,1920))
  self.assertEqual(fine[519,955],255)
  self.assertEqual(r.station_view(frame,False).shape,(480,640))
 def test_full_sensor_preserves_all_edges_and_circle_geometry(self):
  frame=np.zeros((2464,3264,3),np.uint8)
  frame[:20]=255;frame[-20:]=255;frame[:,:20]=255;frame[:,-20:]=255
  cv2.circle(frame,(1632,1232),180,(0,255,0),-1)
  out=r.working_frame(frame)
  self.assertEqual(out.shape,(480,640,3))
  self.assertGreater(out[0,320,0],128);self.assertGreater(out[-1,320,0],128)
  self.assertGreater(out[240,2,0],128);self.assertGreater(out[240,637,0],128)
  ys,xs=np.where((out[:,:,1]>128)&(out[:,:,0]<10))
  self.assertLessEqual(abs(np.ptp(xs)-np.ptp(ys)),1)
 def test_circle_and_coordinate_geometry_survive_working_crop(self):
  frame=np.zeros((1080,1920,3),np.uint8)
  cv2.circle(frame,(960,540),180,(255,255,255),-1)
  out=r.working_frame(frame)
  self.assertEqual(out.shape,(480,640,3))
  ys,xs=np.where(out[:,:,0]>128)
  self.assertLessEqual(abs(np.ptp(xs)-np.ptp(ys)),1)
  self.assertAlmostEqual(float(xs.mean()),320,delta=1)
  self.assertAlmostEqual(float(ys.mean()),240,delta=1)
 def test_reply_occurs_before_camera_release(self):
  cap=Mock();cap.isOpened.return_value=True
  cap.read.return_value=(True,np.zeros((1080,1920,3),np.uint8))
  answer=dict(value='156+123+516+231',kind='qr')
  events=[];cap.release.side_effect=lambda:events.append('release')
  recognizer=Mock();recognizer.recognize.return_value=answer
  with patch.object(r,'open_camera',return_value=cap),patch.object(r,'Recognizer',return_value=recognizer):
   found,_=r.scan_camera('K',task_only=True,on_result=lambda *args:events.append('reply'))
  self.assertEqual(found,answer);self.assertEqual(events,['reply','release'])
 def test_teardown_error_does_not_send_error_after_task_reply(self):
  import ast,os,time
  from pathlib import Path
  source=Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8')
  nodes=[n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name=='run_recognition']
  port=Mock();answer=dict(value='156+123+516+231',kind='qr')
  def scan(*args,**kwargs):
   kwargs['on_result'](answer,np.zeros((1080,1920,3),np.uint8))
   raise OSError('camera teardown')
  scope=dict(os=os,time=time,cv2=cv2,Path=Path,cap=None,cap2=None,ser=port,
             scan_camera=scan,make_frame=r.make_frame,RecognitionError=r.RecognitionError)
  exec(compile(ast.Module(body=nodes,type_ignores=[]),'<reply>','exec'),scope)
  self.assertTrue(scope['run_recognition']('K',task_only=True))
  port.write.assert_called_once_with(r.make_frame('Q',answer['value']))
 def test_valid_task_skips_expensive_opencv_followups(self):
  package=ModuleType('pyzbar');engine=ModuleType('pyzbar.pyzbar')
  engine.decode=Mock(return_value=[SimpleNamespace(type='QRCODE',data=b'156+123+516+231')])
  with patch.dict('sys.modules',{'pyzbar':package,'pyzbar.pyzbar':engine}),patch.object(cv2,'QRCodeDetector') as detector:
   found=r.read_codes(np.zeros((1080,1920,3),np.uint8),'qr',first_valid_task=True)
  self.assertEqual(found['value'],'156+123+516+231');detector.assert_not_called()

if __name__=='__main__':unittest.main()
