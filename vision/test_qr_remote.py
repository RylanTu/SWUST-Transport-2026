import unittest,threading
from unittest.mock import patch
from pathlib import Path
import cv2
from qr_remote import RemoteQR
from station_precision_worker import serve

class RemoteTests(unittest.TestCase):
 def test_native_bytes_without_reencoding_and_local_fallback(self):
  frame=cv2.imread(str(Path(__file__).resolve().parents[1]/'output/dynamic-qr-check-20261107/frame00.png'))
  frame=cv2.resize(frame,(1280,960))
  jpg=cv2.imencode('.jpg',frame)[1].tobytes()
  server=serve('127.0.0.1',0,'test',run=False)
  threading.Thread(target=server.serve_forever,daemon=True).start()
  remote=RemoteQR(server.server_port,'test',timeout=1)
  try:
   with patch('qr_remote.cv2.imencode',side_effect=AssertionError('must preserve camera bytes')):
    self.assertEqual(remote.decode(jpg)['value'],'123+123+213+321')
   remote.retry_at=float('inf')
   self.assertEqual(remote.decode(jpg)['value'],'123+123+213+321')
   with self.assertRaises(ValueError):remote.decode(b'invalid jpeg')
  finally:
   remote.close();server.shutdown();server.server_close()

 def test_roundtrip_and_fallback(self):
  server=serve('127.0.0.1',0,'test',run=False);threading.Thread(target=server.serve_forever,daemon=True).start()
  frame=cv2.imread(str(Path(__file__).resolve().parents[1]/'output/dynamic-qr-check-20261107/frame00.png'))
  self.assertIsNotNone(frame)
  frame=cv2.resize(frame,(720,540))
  remote=RemoteQR(server.server_port,'test')
  try:
   with patch('qr_remote.read_moving_task_qr',side_effect=AssertionError('unexpected fallback')):
    for _ in range(2):
     result=remote.decode(frame)
     self.assertEqual(result['value'],'123+123+213+321')
     self.assertEqual(result['compute_source'],'pc')
   invalid=RemoteQR(server.server_port,'wrong')
   with patch('qr_remote.read_moving_task_qr',return_value={'value':'local'}) as local:
    self.assertEqual(invalid.decode(frame)['compute_source'],'jetson')
    self.assertEqual(invalid.decode(frame)['value'],'local')
    self.assertEqual(local.call_count,2)
   invalid.close()
  finally:remote.close();server.shutdown();server.server_close()
  with patch('qr_remote.read_moving_task_qr',return_value={'value':'local'}):
   self.assertEqual(RemoteQR(server.server_port,'test').decode(frame)['value'],'local')

if __name__=='__main__':unittest.main()
