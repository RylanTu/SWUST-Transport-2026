"""Capture geometry and immediate task response regressions."""
import unittest
from unittest.mock import Mock,patch
from types import ModuleType,SimpleNamespace
import cv2,numpy as np
import recognition as r


def production_material_circles(frame, expected_radius=None, hough_param2=25):
 import ast
 from pathlib import Path
 source=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
 node=next(n for n in source.body if isinstance(n,ast.FunctionDef) and n.name=='material_top_circles')
 scope=dict(cv2=cv2,np=np,color_mask=r.color_mask,COLOR_CALIBRATION=r.COLOR_CALIBRATION)
 exec(compile(ast.Module(body=[node],type_ignores=[]),'production-circle-test','exec'),scope)
 return scope['material_top_circles'](frame,expected_radius=expected_radius,hough_param2=hough_param2)


class HighResolutionTests(unittest.TestCase):
 def test_saved_full_tops_survive_base_rim_and_background_color(self):
  from pathlib import Path
  from material_center_calibration import select_top_candidate,candidate_region_is_full
  # Camera ground projection for this saved calibration is about (343,229).
  config=dict(ground_h=np.eye(3),camera_x_mm=343.4,camera_y_mm=228.7)
  cases=[('raw_before_correction.jpg',(388.5,146.5)),
         ('raw_after_correction.jpg',(291.5,246.5)),
         ('raw_second_position.jpg',(285.5,232.5)),
         ('raw_reflective_top.jpg',(340.5,163.5)),
         ('raw_ground_rim_confusion.jpg',(362,428.5))]
  for detector in (r.material_top_circles,production_material_circles):
   for name,target in cases:
    with self.subTest(detector=detector.__name__,image=name):
     frame=cv2.imread(str(Path(__file__).with_name('testdata')/name))
     rows=[row for row in detector(frame,expected_radius=None,hough_param2=15)
           if row['color']=='1']
     selected=select_top_candidate(rows,config)
     self.assertTrue(candidate_region_is_full(frame,selected,'1',r.color_mask))
     self.assertLess(np.hypot(selected['u']-target[0],selected['v']-target[1]),3)
 def test_dark_red_top_on_white_board_is_not_rejected_as_sidewall(self):
  frame=np.full((480,640,3),200,np.uint8)
  cv2.circle(frame,(355,380),43,(20,20,95),-1)
  for found in (r.material_top_circles(frame,expected_radius=None),production_material_circles(frame)):
   self.assertTrue(any(row['color']=='1' and
       abs(row['u']-355)<5 and abs(row['v']-380)<5 for row in found))
 def test_dark_red_sidewall_inside_red_surround_is_rejected(self):
  frame=np.full((480,640,3),(20,20,180),np.uint8)
  cv2.circle(frame,(355,380),43,(20,20,95),-1)
  for found in (r.material_top_circles(frame,expected_radius=None),production_material_circles(frame)):
   self.assertFalse(any(row['color']=='1' and
       abs(row['u']-355)<5 and abs(row['v']-380)<5 for row in found))
 def test_real_red_top_is_selected_over_ground_rim(self):
  from pathlib import Path
  from material_center_calibration import select_top_candidate
  frame=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_ground_rim_confusion.jpg'))
  config=dict(ground_h=np.eye(3),camera_x_mm=342,camera_y_mm=213)
  for detector in (r.material_top_circles,production_material_circles):
   rows=[row for row in detector(frame,expected_radius=None,hough_param2=15) if row['color']=='1']
   self.assertGreaterEqual(len(rows),2)
   selected=select_top_candidate(rows,config)
   self.assertAlmostEqual(selected['u'],362,delta=6)
   self.assertAlmostEqual(selected['v'],428,delta=6)
 def test_clipped_top_does_not_turn_the_ground_rim_into_a_grasp(self):
  from pathlib import Path
  from material_center_calibration import candidate_region_is_full
  frame=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_top_clipped.jpg'))
  rows=[row for row in r.material_top_circles(frame,expected_radius=None,
                                               hough_param2=15) if row['color']=='1']
  self.assertTrue(rows)
  self.assertFalse(any(candidate_region_is_full(frame,row,'1',r.color_mask)
                       for row in rows))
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
