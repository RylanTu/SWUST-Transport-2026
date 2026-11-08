import unittest
from vision_display_state import select_task
class DisplayStateTest(unittest.TestCase):
 def test_handshake_keeps_station(self):
  for command in ('h','c','#H,1,M','等待发车'):
   self.assertEqual(select_task('station',dict(command=command)), 'station')
 def test_explicit_task_switches(self):
  for command in ('q','1'):self.assertEqual(select_task('station',dict(command=command)), 'qr')
  for command in ('7','9'):self.assertEqual(select_task('qr',dict(command=command)), 'station')
if __name__=='__main__':unittest.main()
