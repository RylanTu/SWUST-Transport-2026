import json,os,unittest
from unittest.mock import Mock,patch
from station_remote import locate,StationImageRejected
class RetryTests(unittest.TestCase):
 def run_case(self,failures):
  capture=Mock();capture.batch.return_value=[b'jpeg']*5
  cameras=Mock();cameras.station_native=capture
  count=[0]
  def response(request,**kwargs):
   count[0]+=1
   headers={k.lower():v for k,v in request.header_items()}
   data=dict(request_id=headers['x-request-id'],calibration_sha256=headers['x-calibration'])
   if count[0]<=failures:data.update(ok=False,error='STATION UNSTABLE')
   else:data.update(ok=True,centers=[[300,240]]*5,center=[300,240])
   result=Mock();result.accepted_id=headers['x-request-id'];result.__enter__=Mock(return_value=result);result.__exit__=Mock(return_value=False);result.read.return_value=json.dumps(data).encode();return result
  with patch('station_remote.prepare',return_value=capture),patch('station_remote.urlopen',side_effect=response),patch.dict(os.environ,SWUST_STATION_BATCH_URL='http://localhost',SWUST_WORKER_TOKEN='test'):
   if failures>=3:
    with self.assertRaises(StationImageRejected):locate(cameras,{},[300,240])
   else:self.assertEqual(locate(cameras,{},[300,240]),[300,240])
  self.assertEqual(capture.batch.call_count,min(failures+1,3));capture.release.assert_not_called()
 def test_retry_recovers(self):self.run_case(2)
 def test_rejection_bounded(self):self.run_case(9)
 def test_no_local_pipeline_on_image_failure(self):
  from vision_targets import run_station_center
  cameras=Mock();send=Mock()
  with patch('station_remote.enabled',return_value=True),patch('station_remote.locate',side_effect=StationImageRejected('unstable')):
   self.assertFalse(run_station_center(cameras,send,calibrated_camera={},calibrated_target=(320,240)))
  cameras.ring.assert_not_called();send.assert_called_once()
if __name__=='__main__':unittest.main()
