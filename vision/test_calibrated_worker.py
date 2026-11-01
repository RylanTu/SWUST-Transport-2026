"""Local HTTP contract: authentication, calibration identity and guarded correction."""
import copy,json,threading,tempfile,unittest,http.client
from pathlib import Path
from http.server import ThreadingHTTPServer
from unittest.mock import patch
import cv2,numpy as np
import station_precision_worker as worker
from calibration_runtime import REVISION
from test_calibration_runtime import profile
from test_station_precision import StationPrecisionTests
class WorkerTests(unittest.TestCase):
 def setUp(self):
  self.temp=tempfile.TemporaryDirectory();self.path=Path(self.temp.name)/'cal.json'
  self.p=profile('gripper');self.path.write_text(json.dumps(dict(mount_revision=REVISION,profiles={'station':profile('station'),'gripper':self.p})))
  servers=[]
  class Server(ThreadingHTTPServer):
   def serve_forever(inner):servers.append(inner)
  with patch.object(worker,'ThreadingHTTPServer',Server):worker.serve('127.0.0.1',0,'test-secret',self.path)
  self.server=servers[0];self.thread=threading.Thread(target=lambda:ThreadingHTTPServer.serve_forever(self.server),daemon=True);self.thread.start()
 def tearDown(self):
  self.server.shutdown();self.server.server_close();self.thread.join();self.temp.cleanup()
 def call(self,path,frame=None,token='test-secret',extra=None):
  c=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=5)
  headers={'Authorization':'Bearer '+token,'X-ROI':json.dumps([0,0,1920,1080])};headers.update(extra or {})
  data=None if frame is None else cv2.imencode('.png',frame)[1].tobytes()
  c.request('GET' if frame is None else 'POST',path,data,headers);r=c.getresponse();status=r.status;body=r.read();c.close()
  return status,json.loads(body) if status==200 else None
 def test_bridge_real_http_contract(self):
  from station_motion_bridge import StationMotionBridge
  import hashlib
  bridge=StationMotionBridge.__new__(StationMotionBridge)
  bridge.config=dict(worker_url='http://127.0.0.1:'+str(self.server.server_port),token='test-secret',calibration_sha256=hashlib.sha256(self.path.read_bytes()).hexdigest())
  bridge.last=bridge.previous=None
  frame,_=StationPrecisionTests.scene()
  result=bridge.infer(frame)
  self.assertEqual(result['coordinate_space'],'undistorted_native')
  self.assertEqual(result['reference']['u'],960)
  bridge.config['calibration_file']=str(self.path)
  bridge.last=bridge.previous=None
  local=bridge.infer_local(frame)
  for key in ('u','v','line_angle_deg','reference','calibration_sha256','coordinate_space'):
   self.assertEqual(local[key],result[key])
 def test_health_and_authentication(self):
  import hashlib
  self.assertEqual(self.call('/health',token='wrong')[0],403)
  status,r=self.call('/health');self.assertEqual(status,200);self.assertEqual(r['version'],worker.VERSION)
  self.assertEqual(r['calibration_sha256'],hashlib.sha256(self.path.read_bytes()).hexdigest())
 def test_station_uses_exported_reference_and_full_frame(self):
  frame,_=StationPrecisionTests.scene();status,r=self.call('/locate',frame)
  self.assertEqual(status,200);self.assertEqual(r['reference']['u'],960)
  self.assertEqual(self.call('/locate',frame[:100,:100],extra={'X-ROI':'[0,0,100,100]'})[0],400)
 def test_gripper_requires_pose_height_and_target_association(self):
  frame=np.full((1080,1920,3),255,np.uint8);cv2.circle(frame,(960,540),45,(0,0,200),-1)
  obs=copy.deepcopy(self.p['reference']);extra={'X-Observation':json.dumps(obs),'X-Anchor':'[960,540]','X-Color':'1'}
  status,r=self.call('/gripper',frame,extra=extra);self.assertEqual(status,200);self.assertFalse(r['motion_sent'])
  self.assertLess(abs(r['correction']['push']),.1)
  obs['pose']['push_mm']=180;extra['X-Observation']=json.dumps(obs)
  self.assertEqual(self.call('/gripper',frame,extra=extra)[0],400)
  extra.pop('X-Anchor');self.assertEqual(self.call('/gripper',frame,extra=extra)[0],400)
