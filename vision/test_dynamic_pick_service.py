"""在线协议、运动相机几何及控制决策测试；不打开串口、不驱动实车。"""
import copy
import json
import struct
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from dynamic_pick_service import Geometry, DynamicPickService, packet
from dynamic_grasp import Limits, Tracker
from vision_protocol import VisionSerial
from held_station_profile import load_held_station
from dynamic_inference import InferenceBackend


def calibration():
    # 仅仿真夹具参数，绝不作为实车标定文件发布。
    return dict(schema=1, mount_revision='guide-forward-25-v1',
                hand_eye_validated=True, timing_validated=True,
                swept_volume_validated=True, capture_validated=True,
                camera_matrix=[[500, 0, 320], [0, 500, 240], [0, 0, 1]],
                distortion=[0]*5, image_size=[640, 480],
                tool_from_camera=[[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 100], [0, 0, 0, 1]],
                base_radius_mm=100, home_grip_z_mm=150, yaw_zero_deg=180, yaw_sign=1,
                validated_joint_box=[[25, 190], [0, 135], [130, 230]],
                camera_latency_seconds=.04, feedback_latency_seconds=.005, command_latency_seconds=.01, encoder_latency_seconds=0,
                materials={'1': dict(top_z_mm=100, grasp_z_mm=100, top_radius_mm=20)},
                limits=dict(max_frame_age=.12, max_prediction=.4, max_target_speed=500,
                            max_prediction_error=20, capture_error=2, capture_relative_speed=10,
                            stable_seconds=.08, close_seconds=.06, timeout_seconds=20,
                            lift_clearance=50, approach_error=30, descent_rate=100,
                            approach_clearance=10, height_tolerance=1))


class Port:
    def __init__(self, data=b''):
        self.data, self.sent = data, []
    @property
    def in_waiting(self): return len(self.data)
    def read(self, n):
        value, self.data = self.data[:n], self.data[n:]
        return value
    def write(self, data): self.sent.append(data)


def decode(frame):
    assert len(frame) == 19 and frame[:2] == b'\xffD' and frame[-1] == 254
    xor = 0
    for value in frame[1:-1]: xor ^= value
    assert xor == 0
    return struct.unpack('<HHBhhhHH', frame[2:17])


class DynamicOnlineTests(unittest.TestCase):
    def test_binary_contract_signed_tenths(self):
        self.assertEqual(decode(packet(65535, 123, 1, [40.2, 20.1, 180], 70.2, 60)),
                         (65535, 123, 1, 402, 201, 1800, 71, 60))
        with self.assertRaises((ValueError, OverflowError)):
            packet(1, 2, 1, [float('nan'), 0, 0])

    def test_serial_fragment_and_latest_only(self):
        p = Port(b'#D,1,1,1,10,40,0,180\n#D,1,2,1,50,40,0,180\n#X,1,1\n7')
        serial = VisionSerial(p)
        self.assertIn(',2,', serial.receive())
        self.assertEqual(serial.receive(), '#X,1,1')
        self.assertEqual(serial.receive(), '7')
        p.data = b'#D,2,1,'
        self.assertIsNone(serial.receive())
        p.data = b'1,100,40,0,180\n'
        self.assertEqual(serial.receive(), '#D,2,1,1,100,40,0,180')

    def test_camera_motion_projection_invariant(self):
        from dynamic_grasp import pixel_to_base
        g = Geometry(calibration())
        point = np.array([170., 20., 100.])
        for pose in ([40, 0, 180], [60, 40, 190], [80, 45, 175]):
            uv = g.project(point, pose)
            result = pixel_to_base(uv, g.k, g.camera(pose), 100)
            np.testing.assert_allclose(result, point, atol=1e-8)
            desired = g.inverse(point[:2], 100, pose[2])
            np.testing.assert_allclose(g.tool(desired)[:3, 3], point, atol=1e-8)

    def test_bad_rotation_rejected(self):
        c = calibration(); c['tool_from_camera'][0][0] = 2
        with self.assertRaises(ValueError): Geometry(c)

    def test_real_detector_handles_growing_target(self):
        import cv2
        from dynamic_pick_service import detect
        c = calibration(); g = Geometry(c)
        point = np.array([160., 0., 100.])
        for pose in ([40, 0, 180], [50, 30, 180], [60, 45, 180]):
            uv = g.project(point, pose)
            radius = np.linalg.norm(g.project(point+[20, 0, 0], pose)-uv)
            frame = np.full((480, 640, 3), 180, np.uint8)
            cv2.circle(frame, tuple(map(int, np.round(uv))), int(round(radius)), (0, 0, 220), -1)
            rows = detect(frame, g, pose, dict(c['materials']['1'], color='1'))
            self.assertTrue(rows)
            self.assertLess(min(np.linalg.norm(row-point[:2]) for row in rows), 1.)

    def test_uncalibrated_replies_abort(self):
        c = calibration(); c['hand_eye_validated'] = False
        p = Port(); service = DynamicPickService(None, p, c)
        service.handle('#D,1,2,1,100,40,0,180,0,0,2')
        self.assertEqual(decode(p.sent[-1])[2], 3)

    def make_service(self):
        c = calibration(); port = Port()
        service = DynamicPickService(None, port, c); service.load()
        service.material = c['materials']['1']
        service.tracker = Tracker(service.limits)
        service.last_pose = None; service.stable_since = None
        service.closing = False
        return service, port

    def test_parallel_descent_then_close(self):
        service, port = self.make_service()
        pose = np.array([40., 0., 180.])
        actions = []
        for index in range(80):
            now = 1+index*.04
            # 固定基座物块；相机随机构动，检测已投影到基座。
            service.tracker.observe('1', now-.04, [160, 0], now)
            if service.tracker.count < 3: continue
            with patch('dynamic_pick_service.time.monotonic', return_value=now):
                service.command(1, index+1, pose, now-.005, now-.04)
            decoded = decode(port.sent[-1]); actions.append(decoded[2])
            target = np.array(decoded[3:6])/10.
            if decoded[2] == 1:
                if index == 2:
                    self.assertGreater(target[0], pose[0])
                    self.assertGreater(target[1], pose[1])
                pose = target  # 模拟实际编码器随后到位，不冒充真实硬件测试。
            if decoded[2] == 2: break
        self.assertIn(2, actions)
        self.assertTrue(service.closing)

    def test_service_session_to_completion_and_replay(self):
        from unittest.mock import Mock
        class Frames:
            def __init__(self, *args): pass
            def snapshot(self, before=None): return (time.monotonic()-.04, np.zeros((480, 640, 3), np.uint8))
            def close(self): pass
        service = DynamicPickService(Mock(), Port(), calibration())
        pose = np.array([40., 0., 180.])
        with patch('dynamic_pick_service.LatestFrame', Frames), patch('dynamic_inference.InferenceBackend.detect', return_value=[np.array([160., 0.])]):
            for index in range(100):
                now = 1+index*.04
                line = '#D,42,%d,1,%d,%.2f,%.2f,%.2f,0,0,2' % (index+1, 1000+index*40, *pose)
                with patch('dynamic_pick_service.time.monotonic', return_value=now):
                    service.handle(line)
                    count = len(service.port.sent)
                    service.handle(line)  # 重复遥测不能重复推进状态或关闭夹爪。
                    self.assertEqual(len(service.port.sent), count)
                reply = decode(service.port.sent[-1])
                if reply[2] == 1: pose = np.array(reply[3:6])/10.
                if reply[2] == 2: break
            self.assertTrue(service.closing)
            service.handle('#X,42,1')
            self.assertIsNone(service.session)
            self.assertIsNone(service.reader)

    def test_old_image_holds_without_close(self):
        service, port = self.make_service()
        with patch('dynamic_pick_service.time.monotonic', return_value=5):
            service.command(1, 3, np.array([40, 0, 180]), 4.99, 4)
        self.assertEqual(decode(port.sent[-1])[2], 0)

    def test_low_pose_mismatch_recovers_up_without_sweeping(self):
        service, port = self.make_service()
        for t in (1., 1.04, 1.08):
            service.tracker.observe('1', t, [200, 0], t)
        with patch('dynamic_pick_service.time.monotonic', return_value=1.1):
            service.command(1, 4, np.array([60., 50., 180.]), 1.095, 1.08)
        reply = decode(port.sent[-1])
        self.assertEqual(reply[2], 1)
        self.assertEqual(reply[3], 600)
        self.assertLess(reply[4], 500)  # 升降向下为正，减小表示抬升。

    def test_online_moving_target_can_reach_close_gate(self):
        service, port = self.make_service()
        pose = np.array([40., 0., 180.])
        for index in range(100):
            now = 1+index*.04
            service.tracker.observe('1', now-.04, [160+20*(now-1-.04), 0], now)
            if service.tracker.count < 3: continue
            with patch('dynamic_pick_service.time.monotonic', return_value=now):
                service.command(1, index+1, pose, now-.005, now-.04)
            reply = decode(port.sent[-1])
            if reply[2] == 1: pose = np.array(reply[3:6])/10.
            if reply[2] == 2: break
        self.assertTrue(service.closing)

    def test_held_camera_requires_correct_yaw_and_role(self):
        data = dict(validated=True, mount_revision='guide-forward-25-v1', camera_role='station',
                    camera_moves_with=['yaw'], pickup_yaw_deg=155.2, target=[320, 240],
                    sensor_size=[1920, 1080], body_mapping_validated=True,
                    camera=dict(camera_matrix=calibration()['camera_matrix'], distortion=[0]*5,
                                body_mm_from_working_pixel=[[-1, 0], [0, -1]]))
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)/'held.json'; p.write_text(json.dumps(data), encoding='utf-8')
            self.assertEqual(load_held_station(155.2, p)['camera_role'], 'station')
            with self.assertRaisesRegex(ValueError, 'HELD YAW CAL'):
                load_held_station(180, p)
            data['camera_role'] = 'gripper'
            p.write_text(json.dumps(data), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'HELD CAMERA ROLE'):
                load_held_station(155.2, p)

    def test_held_mapping_preserves_cross_axis_signs(self):
        from held_station_profile import held_metric_packet
        camera = dict(body_mm_from_working_pixel=[[0, -2], [3, 0]])
        coarse = held_metric_packet([330, 245], [320, 240], camera, False)
        movement = [(int(coarse[:4])-316)*1.1805555, (int(coarse[4:8])-238)*1.1805555]
        np.testing.assert_allclose(movement, [-10, 30], atol=.6)
        # The 1080p input crop and the legacy packet decoder use different scales.
        target = np.array([320., 240.])
        center = (target + [10., 5.] + .5) * 2.25 - .5 + [240., 0.]
        fine = held_metric_packet(center, target, camera, True)
        movement = [(int(fine[:4])-955)*1.1805555*636/3264,
                    (int(fine[4:8])-519)*1.1805555*480/2464]
        np.testing.assert_allclose(movement, [-10, 30], atol=.15)

    def test_remote_timeout_discards_old_frame_then_uses_local(self):
        from unittest.mock import Mock
        c = calibration(); c['worker_url'] = 'http://127.0.0.1:18978'
        local = Mock(return_value=[np.array([160., 0.])])
        backend = InferenceBackend(c, local)
        args = (np.zeros((480, 640, 3), np.uint8), Geometry(c), [40, 0, 180], {'color': '1'}, None)
        with patch.dict('os.environ', {'SWUST_WORKER_TOKEN': 'test-only'}), patch('dynamic_inference.urlopen', side_effect=TimeoutError):
            self.assertEqual(backend.detect(*args), [])
            self.assertIsNone(backend.last_source)
            local.assert_not_called()
            self.assertEqual(len(backend.detect(*args)), 1)
            self.assertEqual(backend.last_source, 'jetson')
            local.assert_called_once()

    def test_remote_auth_error_does_not_hide_bad_configuration(self):
        from urllib.error import HTTPError
        from unittest.mock import Mock
        c = calibration(); c['worker_url'] = 'http://127.0.0.1:18978'
        local = Mock(); backend = InferenceBackend(c, local)
        with patch.dict('os.environ', {'SWUST_WORKER_TOKEN': 'test-only'}), patch('dynamic_inference.urlopen', side_effect=HTTPError('test', 403, 'forbidden', {}, None)):
            with self.assertRaises(ValueError):
                backend.detect(np.zeros((480, 640, 3), np.uint8), Geometry(c), [40, 0, 180], {'color': '1'}, None)
        local.assert_not_called()

    def test_remote_jpeg_carries_calibrated_stop_window(self):
        import json
        from unittest.mock import MagicMock, Mock
        config = calibration()
        config.update(worker_url='http://127.0.0.1:18978', worker_image_codec='jpeg')
        local = Mock()
        backend = InferenceBackend(config, local)

        def reply(request, timeout):
            self.assertEqual(request.get_header('Content-type'), 'image/jpeg')
            self.assertTrue(request.data.startswith(b'\xff\xd8'))
            self.assertEqual(json.loads(request.get_header('X-stop-window')), [160., 10., 20.])
            response = MagicMock()
            response.__enter__.return_value = response
            response.headers = {'X-Request-ID': request.get_header('X-request-id')}
            response.read.return_value = json.dumps({'calibration_sha256': backend.digest,
                                                     'points': [[161., 10.]]}).encode()
            return response

        with patch.dict('os.environ', {'SWUST_WORKER_TOKEN': 'test-only'}), patch('dynamic_inference.urlopen', side_effect=reply):
            rows = backend.detect(np.zeros((480, 640, 3), np.uint8), Geometry(config),
                                  [40, 0, 180], {'color': '1'}, None,
                                  stop_window=(np.array([160., 10.]), 20.))
        np.testing.assert_allclose(rows, [[161., 10.]])
        self.assertEqual(backend.last_source, 'pc')
        local.assert_not_called()


if __name__ == '__main__': unittest.main()
