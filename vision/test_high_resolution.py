"""Capture geometry and immediate task response regressions."""
import unittest
from unittest.mock import Mock,patch
from types import ModuleType,SimpleNamespace
import cv2,numpy as np
import recognition as r


class HighResolutionTests(unittest.TestCase):
 def test_reflective_center_survives_mirror_and_exposure_changes(self):
  from pathlib import Path
  from material_center_calibration import select_top_candidate,candidate_region_is_full
  original=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_reflective_top.jpg'))
  for mirror in (False,True):
   for gain in (.85,1.,1.15):
    frame=cv2.convertScaleAbs(original,alpha=gain)
    target=np.array([340.5,163.5]);cx=343.4
    if mirror:
     frame=cv2.flip(frame,1);target[0]=frame.shape[1]-1-target[0];cx=frame.shape[1]-1-cx
    rows=[row for row in r.material_top_circles(frame,expected_radius=None,hough_param2=15) if row['color']=='1']
    selected=select_top_candidate(rows,dict(ground_h=np.eye(3),camera_x_mm=cx,camera_y_mm=228.7))
    with self.subTest(mirror=mirror,gain=gain):
     self.assertLess(np.linalg.norm(np.array([selected['u'],selected['v']])-target),3)
     self.assertTrue(candidate_region_is_full(frame,selected,'1',r.color_mask))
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
  for detector in (r.material_top_circles,):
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
  for found in (r.material_top_circles(frame,expected_radius=None),):
   self.assertTrue(any(row['color']=='1' and
       abs(row['u']-355)<5 and abs(row['v']-380)<5 for row in found))
 def test_dark_red_sidewall_inside_red_surround_is_rejected(self):
  frame=np.full((480,640,3),(20,20,180),np.uint8)
  cv2.circle(frame,(355,380),43,(20,20,95),-1)
  for found in (r.material_top_circles(frame,expected_radius=None),):
   self.assertFalse(any(row['color']=='1' and
       abs(row['u']-355)<5 and abs(row['v']-380)<5 for row in found))
 def test_real_red_top_is_selected_over_ground_rim(self):
  from pathlib import Path
  from material_center_calibration import select_top_candidate
  frame=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_ground_rim_confusion.jpg'))
  config=dict(ground_h=np.eye(3),camera_x_mm=342,camera_y_mm=213)
  for detector in (r.material_top_circles,):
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
 def test_ring_view_keeps_native_pixels_for_refinement(self):
  from vision_targets import station_view
  frame=np.zeros((2464,3264),np.uint8)
  calibration=dict(camera_matrix=np.array([[600,0,320],[0,600,240],[0,0,1]]),distortion=np.zeros(5))
  fine=station_view(frame,True,calibration=calibration)
  self.assertEqual(fine.shape,(1080,1920))
  self.assertEqual(station_view(frame,False,calibration=calibration).shape,(2464,3264))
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
 def test_valid_task_skips_expensive_opencv_followups(self):
  package=ModuleType('pyzbar');engine=ModuleType('pyzbar.pyzbar')
  engine.decode=Mock(return_value=[SimpleNamespace(type='QRCODE',data=b'156+123+516+231')])
  with patch.dict('sys.modules',{'pyzbar':package,'pyzbar.pyzbar':engine}),patch.object(cv2,'QRCodeDetector') as detector:
   found=r.read_codes(np.zeros((1080,1920,3),np.uint8),'qr',first_valid_task=True)
  self.assertEqual(found['value'],'156+123+516+231');detector.assert_not_called()

if __name__=='__main__':unittest.main()
