import unittest
from unittest.mock import Mock,patch
from urllib.error import HTTPError
import station_motion_bridge as m

class FallbackTests(unittest.TestCase):
 def setUp(self):
  self.clock=0.;self.frames=[]
  self.b=m.StationMotionBridge.__new__(m.StationMotionBridge)
  self.b.config={'local_fallback_enabled':True}
  self.b.camera=Mock(seq=0)
  def fresh(minimum,**kw):
   self.clock+=.1;frame=object();self.frames.append(frame)
   return frame,minimum+1,self.clock
  self.b.camera.fresh.side_effect=fresh
  self.result=dict(u=100,v=100,line_angle_deg=0,reference=dict(u=100,v=100,line_angle_deg=0))
  self.b.infer=Mock(return_value=self.result)
  self.b.infer_local=Mock(return_value=self.result)
  self.timepatch=patch.object(m.time,'monotonic',side_effect=lambda:self.clock);self.timepatch.start()
  self.sleeppatch=patch.object(m.time,'sleep');self.sleeppatch.start()
  self.addCleanup(self.timepatch.stop);self.addCleanup(self.sleeppatch.stop)
 def test_disconnect_fresh_local_cooldown_and_recovery(self):
  self.b.infer.side_effect=ConnectionResetError()
  self.assertEqual(self.b.position()['backend'],'jetson')
  self.assertEqual(self.b.infer_local.call_count,3)
  self.assertIsNot(self.b.infer_local.call_args_list[0].args[0],self.frames[0])
  self.b.position();self.assertEqual(self.b.infer.call_count,1)
  self.clock+=6;self.b.infer.side_effect=None
  self.assertEqual(self.b.position()['backend'],'pc')
  self.assertEqual(self.b.infer.call_count,4)
 def test_partial_remote_samples_not_mixed(self):
  self.b.infer.side_effect=[self.result,self.result,ConnectionResetError()]
  self.b.position();self.assertEqual(self.b.infer_local.call_count,3)
 def test_auth_and_config_do_not_fallback(self):
  for error in (HTTPError('url',403,'auth',{},None),ValueError('CALIBRATION VERSION MISMATCH')):
   self.b.infer.side_effect=error
   with self.assertRaises(type(error)):self.b.position()
  self.b.infer_local.assert_not_called()
 def test_no_detection_is_not_disconnect(self):
  self.b.infer.return_value=None
  with self.assertRaisesRegex(ValueError,'TIMEOUT'):self.b.position()
  self.b.infer_local.assert_not_called()
 def test_local_stale_result_rejected(self):
  self.b.infer.side_effect=ConnectionResetError()
  def slow(frame):self.clock+=1.1;return self.result
  self.b.infer_local.side_effect=slow
  with self.assertRaisesRegex(ValueError,'TIMEOUT'):self.b.position()
 def test_local_calibration_mismatch_rejected(self):
  self.b.config.update(calibration_file='unused.json',calibration_sha256='expected')
  with patch('calibration_runtime.RuntimeCalibration',return_value=Mock(digest='wrong')):
   with self.assertRaisesRegex(ValueError,'LOCAL CALIBRATION'):self.b._local_calibration()

if __name__=='__main__':unittest.main()
