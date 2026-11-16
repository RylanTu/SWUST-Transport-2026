import unittest
from unittest.mock import Mock,patch
import numpy as np
from station_local_batch import analyze,locate
from station_remote import StationImageRejected

class LocalBatchTests(unittest.TestCase):
    def test_five_frames_and_missing_frame_rejected(self):
        with self.assertRaises(ValueError):analyze([],{},[320,240],'edge')
        with patch('station_local_batch.cv2.imdecode',return_value=np.zeros((1080,1920,3),np.uint8)),patch('vision_targets.station_view',return_value=np.zeros((480,640,3),np.uint8)),patch('station_ring.find_station_center',return_value=None):
            with self.assertRaises(StationImageRejected):analyze([b'x']*5,{},[320,240],'edge')

    def test_rejected_images_bounded_no_network_no_fallback(self):
        camera=Mock()
        with patch('station_local_batch.prepare',return_value=Mock(batch=Mock(return_value=[b'x']*5))),patch('station_local_batch.analyze',side_effect=StationImageRejected('STATION UNSTABLE')) as work,patch('station_local_batch.close') as close,patch('urllib.request.urlopen',side_effect=AssertionError('network forbidden')):
            with self.assertRaises(StationImageRejected):locate(camera,{},[320,240])
            self.assertEqual(work.call_count,3);close.assert_not_called()

    def test_capture_failure_releases_camera_for_local_fallback(self):
        camera=Mock()
        with patch('station_local_batch.prepare',side_effect=OSError('camera failed')),patch('station_local_batch.close') as close:
            self.assertIsNone(locate(camera,{},[320,240]));close.assert_called_once_with(camera)

    def test_success_sets_angle_without_network(self):
        camera=Mock()
        with patch('station_local_batch.prepare',return_value=Mock(batch=Mock(return_value=[b'x']*5))),patch('station_local_batch.analyze',return_value=([320,240],.2)),patch('urllib.request.urlopen',side_effect=AssertionError('network forbidden')):
            self.assertEqual(locate(camera,{},[320,240]),[320,240]);self.assertEqual(camera.station_angle_deviation_deg,.2)

if __name__=='__main__':unittest.main()
