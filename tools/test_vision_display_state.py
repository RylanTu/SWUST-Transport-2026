import unittest
from vision_display_state import select_task, visual_stage, station_numbers
class DisplayStateTest(unittest.TestCase):
 def test_handshake_keeps_station(self):
  for command in ('h','c','#H,1,M','等待发车'):
   self.assertEqual(select_task('station',dict(command=command)), 'station')
 def test_explicit_task_switches(self):
  for command in ('q','1'):self.assertEqual(select_task('station',dict(command=command)), 'qr')
  for command in ('7','9'):self.assertEqual(select_task('qr',dict(command=command)), 'station')
class StageDataTest(unittest.TestCase):
 def test_stage_matches_actual_reply_not_motion_completion(self):
  self.assertEqual(visual_stage({'service':'inactive'})[0],'idle')
  self.assertEqual(visual_stage({'service':'active','visual_phase':'station_processing'})[1],'正在识别三圆')
  self.assertEqual(visual_stage({'service':'active','visual_phase':'station_result'})[1],'定位结果已返回')
  self.assertEqual(visual_stage({'service':'active','command':'c','qr_result':'123'})[0],'ready')
  self.assertEqual(visual_stage({'service':'active','command':'1','qr_result':'123','qr_running':False})[1],'扫码完成')
 def test_numbers_and_missing_data(self):
  details,timing=station_numbers({'center':[310,240],'target':[315,248],'centers':[[310,240]]*5,'refinement':'polar','upload_ms':123,'compute_ms':456})
  self.assertIn('310.00 / 240.00',details)
  self.assertIn('5 / 5',details)
  self.assertIn('边缘 + 极坐标',details)
  self.assertIn('123 ms',timing)
  details,timing=station_numbers({})
  self.assertIn('— / —',details)
  self.assertNotIn('0 ms',timing)
if __name__=='__main__':unittest.main()
