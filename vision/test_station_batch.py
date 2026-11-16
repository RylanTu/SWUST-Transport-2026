"""无设备回归：批处理边界、稳定门槛、回包关联及本地回退。"""
import json
import os
import unittest
from unittest.mock import Mock, patch
import numpy as np
from station_batch_protocol import pack_frames, unpack_frames, average_centers, profile_digest
from station_remote import validate_reply, locate


class BatchTests(unittest.TestCase):
    def test_line_deviation_corrects_mount_angle_and_wraps_reversed_lines(self):
        from held_station_profile import held_line_deviation_deg
        a = np.deg2rad(12)
        camera = {'body_mm_from_working_pixel': [[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]}
        self.assertAlmostEqual(held_line_deviation_deg([15, -165, 15, -165, 15], camera), 3.)
        self.assertIsNone(held_line_deviation_deg([15, None], camera))
        self.assertIsNone(held_line_deviation_deg([15], {}))

    def test_gradual_drift_is_not_stationary(self):
        # 相邻仅差1.5像素，五帧已走6像素；旧检查会错误通过。
        with self.assertRaisesRegex(ValueError, 'STATION UNSTABLE'):
            average_centers([[300 + i * 1.5, 240] for i in range(5)])
        np.testing.assert_allclose(
            average_centers([[300 + i, 240] for i in range(5)]), [302, 240])

    def test_binary_roundtrip_and_truncation(self):
        blobs=[b'jpeg'+bytes([i]) for i in range(5)]
        body=pack_frames(blobs)
        self.assertEqual(unpack_frames(body),blobs)
        for invalid in (body[:-1],body+b'x',b'',b'\xff'*4):
            with self.assertRaises(ValueError):unpack_frames(invalid)

    def test_mean_and_invalid_frames(self):
        points=[[300+i*.1,240] for i in range(5)]
        np.testing.assert_allclose(average_centers(points),[300.2,240])
        for invalid in (points[:4],points[:4]+[None],points[:4]+[[330,240]],points[:4]+[[float('nan'),240]]):
            with self.assertRaises(ValueError):average_centers(invalid)

    def test_request_and_profile_match(self):
        result=dict(ok=True,request_id='new',calibration_sha256='hash',center=[300,240],centers=[[300,240]]*5)
        self.assertEqual(validate_reply(result,'new','hash'),[300,240])
        for key,value in [('request_id','old'),('calibration_sha256','old'),('center',[301,240]),('ok',False)]:
            with self.assertRaises(ValueError):validate_reply(dict(result,**{key:value}),'new','hash')

    def test_digest_changes_with_calibration(self):
        self.assertNotEqual(profile_digest({'k':1},[1,2]),profile_digest({'k':2},[1,2]))

    @patch('station_remote.prepare')
    @patch('station_remote.urlopen')
    def test_remote_angle_is_reported_with_accepted_position(self, http, prepare):
        cameras=Mock()
        prepare.return_value.batch.return_value=[b'jpeg']*5
        camera={'k':1}
        target=[300,240]
        def reply(request, timeout):
            wrapper=http.return_value
            wrapper.__enter__.return_value.accepted_id=request.get_header('X-request-id')
            wrapper.__enter__.return_value.read.return_value=json.dumps(dict(
                request_id=request.get_header('X-request-id'),
                calibration_sha256=profile_digest(camera,target), ok=True,
                center=target, centers=[target]*5, angle_deviation_deg=-2.75)).encode()
            return wrapper
        http.side_effect=reply
        with patch.dict(os.environ,SWUST_STATION_BATCH_URL='http://localhost',SWUST_WORKER_TOKEN='test'):
            self.assertEqual(locate(cameras,camera,target),target)
        self.assertEqual(cameras.station_angle_deviation_deg,-2.75)

    @patch('station_remote.prepare')
    @patch('station_remote.urlopen',side_effect=TimeoutError('offline'))
    def test_network_failure_releases_native_for_local_fallback(self,http,prepare):
        cameras=Mock();capture=Mock();capture.batch.return_value=[b'jpeg']*5
        cameras.station_native=capture;prepare.return_value=capture
        with patch.dict(os.environ,SWUST_STATION_BATCH_URL='http://localhost',SWUST_WORKER_TOKEN='test'):
            self.assertIsNone(locate(cameras,{},[300,240]))
        capture.release.assert_called_once()
        self.assertIsNone(cameras.station_native)

    @patch('station_remote.time.monotonic',side_effect=[0,0,0,2])
    @patch('station_remote.prepare')
    @patch('station_remote.urlopen')
    def test_late_reply_rejected(self,http,prepare,clock):
        cameras=Mock();capture=Mock();capture.batch.return_value=[b'jpeg']*5
        cameras.station_native=capture;prepare.return_value=capture
        http.return_value.__enter__.return_value.read.return_value=b'{}'
        with patch.dict(os.environ,SWUST_STATION_BATCH_URL='http://localhost',SWUST_WORKER_TOKEN='test'):
            self.assertIsNone(locate(cameras,{},[300,240]))
        capture.release.assert_called_once()

class RuntimeIntegrationTests(unittest.TestCase):
    @patch('station_remote.enabled', return_value=False)
    @patch('held_station_profile.held_metric_packet', return_value='031602382A+0000')
    def test_local_drift_requires_a_new_stable_window(self, packet, enabled):
        import vision_targets as v
        frame = np.zeros((1080,1920,3), np.uint8)
        cameras = Mock(); send = Mock()
        cameras.ring.return_value.read.return_value = (True, frame)
        positions = [300,301.5,303,304.5,306,306,306,306,306]
        rows = [dict(u=x,v=240.,line_angle_deg=0,circles=[]) for x in positions]
        with patch.object(v,'station_view',return_value=frame), patch.object(
                v,'find_station_center',side_effect=rows):
            self.assertTrue(v.run_station_center(cameras,send,
                calibrated_camera={},calibrated_target=(320,240)))
        self.assertGreaterEqual(cameras.ring.return_value.read.call_count,8)
        send.assert_called_once()

    @patch('station_remote.enabled',return_value=True)
    @patch('station_remote.locate',return_value=[300.2,240.1])
    @patch('held_station_profile.held_metric_packet',return_value='031602382A+0000')
    def test_remote_success_uses_existing_metric_packet(self,packet,locate,enabled):
        from vision_targets import run_station_center
        cameras=Mock();send=Mock()
        self.assertTrue(run_station_center(cameras,send,calibrated_camera={},calibrated_target=(320,240)))
        cameras.ring.assert_not_called()
        packet.assert_called_once_with([300.2,240.1],(320,240),{},False,metric_tenths=False)
        self.assertEqual(send.call_count,1)

    @patch('station_remote.enabled',return_value=True)
    @patch('station_remote.locate',return_value=None)
    @patch('held_station_profile.held_metric_packet',return_value='031602382A+0000')
    def test_remote_failure_never_runs_local_path(self,packet,locate,enabled):
        import vision_targets as v
        frame=np.zeros((1080,1920,3),np.uint8);cameras=Mock();send=Mock()
        cameras.ring.return_value.read.return_value=(True,frame)
        row=dict(u=300.,v=240.,line_angle_deg=0,circles=[])
        with patch.object(v,'station_view',return_value=frame),patch.object(v,'find_station_center',return_value=row):
            self.assertFalse(v.run_station_center(cameras,send,calibrated_camera={},calibrated_target=(320,240)))
        cameras.ring.assert_not_called()
        packet.assert_not_called()
        self.assertEqual(locate.call_count,3)
        self.assertEqual(send.call_count,1)

class FreshFrameTests(unittest.TestCase):
    def capture(self, frames):
        import threading
        from collections import deque
        from station_native_capture import StationMJPEG
        capture=StationMJPEG.__new__(StationMJPEG)
        capture.condition=threading.Condition()
        capture.pipeline=Mock()
        capture.pipeline.get_clock.return_value.get_time.return_value=200
        capture.pipeline.get_base_time.return_value=100
        capture.closed=False;capture.error=None;capture.frames=deque(frames)
        return capture

    def test_excludes_pre_request_frames(self):
        frames=[(90,1,b'old')]+[(100+i,2+i,bytes([i])) for i in range(5)]
        self.assertEqual(self.capture(frames).batch(),[bytes([i]) for i in range(5)])

    def test_duplicate_pts_or_missing_sequence_is_rejected(self):
        for frames in ([(100,1,b'a')]*5,[(100+i,2*i,b'a') for i in range(5)]):
            with self.assertRaises(ValueError):self.capture(frames).batch()

    def test_camera_failure_not_old_success(self):
        capture=self.capture([(100+i,i,b'a') for i in range(5)])
        capture.error='camera lost'
        with self.assertRaises(OSError):capture.batch()

if __name__=='__main__':unittest.main()
