"""Exercise the actual service boundary with fake devices, without robot motion."""
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace
import SWUST2026 as service
from recognition import RecognitionError
from vision_capture import Cameras
from vision_protocol import VisionSerial


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.port = Mock(in_waiting=0)
        self.cameras = Mock()
        self.scanner = Mock()
        self.app = service.VisionService(self.port, self.cameras, self.scanner)
        self.app.serial.send = Mock()
        self.scanner.running.return_value = False
        self.scanner.snapshot.return_value = (None, None)

    def test_qr_prefetch_is_sent_once_only_when_requested(self):
        self.cameras.take_task.return_value = 'warm camera'
        self.app.handle_command('q')
        self.scanner.start.assert_called_once_with('warm camera')
        self.app.serial.send.assert_not_called()
        self.scanner.running.return_value = True
        self.app.handle_command('1')
        self.app.serial.send.assert_not_called()
        self.scanner.snapshot.return_value = ('156+123+516+231', None)
        self.app.deliver_task_if_ready()
        self.app.deliver_task_if_ready()
        self.app.serial.send.assert_called_once_with('156+123+516+231', ord('Q'))
        self.assertEqual(self.app.task, '156+123+516+231')

    def test_both_raw_batches_use_the_correct_task_colors(self):
        self.app.task = '156+123+516+231'
        with patch.object(service, 'run_height_grasp_target') as locate:
            for command in 'jklmno':
                self.app.handle_command(command)
        self.assertEqual([call.args[2] for call in locate.call_args_list], list('156516'))
        self.assertTrue(all(call.args[:2] == (self.cameras, self.app.serial.send)
                            for call in locate.call_args_list))

    def test_pending_colour_mask_keeps_its_colours(self):
        with patch.object(service, 'run_height_grasp_target') as locate:
            self.app.handle_command('&15')
        locate.assert_called_once_with(self.cameras, self.app.serial.send, '1',
                                       allowed_colors=('1','3','5'))

    def test_station_commands_keep_coarse_and_fine_modes(self):
        with patch.object(service, 'run_station_center') as locate:
            for command in '7890':
                self.app.handle_command(command)
        self.assertEqual([call.args[2] for call in locate.call_args_list],
                         ['coarse', 'fine', 'coarse', 'fine'])
        self.assertEqual([call.kwargs['archive'] for call in locate.call_args_list],
                         [False, False, True, True])

    def test_warmup_does_not_measure_a_position(self):
        with patch.object(service, 'run_height_grasp_target') as locate:
            self.app.handle_command('p')
        self.cameras.material.assert_called_once()
        locate.assert_not_called()
        self.app.serial.send.assert_not_called()

    def test_raw_fault_replies_and_releases_camera(self):
        self.app.task = '156+123+516+231'
        with patch.object(service, 'run_height_grasp_target', side_effect=RecognitionError('FRAME ERROR')):
            self.app.handle_command('j')
        self.app.serial.send.assert_called_once_with('FRAME ERROR', ord('E'))
        self.cameras.close_positioning.assert_called_once()

    def test_no_default_task_is_used_before_scanning(self):
        with patch.object(service, 'run_height_grasp_target') as locate:
            self.app.handle_command('j')
        locate.assert_not_called()
        self.app.serial.send.assert_called_once_with('TASK NOT READY', ord('E'))

    def test_qr_camera_failure_retries_once(self):
        self.app.task_requested = True
        self.scanner.snapshot.return_value = (None, 'FRAME ERROR')
        self.app.deliver_task_if_ready()
        self.scanner.start.assert_called_once()
        self.app.serial.send.assert_not_called()
        self.app.deliver_task_if_ready()
        self.app.serial.send.assert_called_once_with('FRAME ERROR', ord('E'))

    def test_prewarm_finishes_before_automatic_ready(self):
        events = []
        self.cameras.prepare_task.side_effect = lambda: events.append('qr')
        self.cameras.material.side_effect = lambda: events.append('material')
        self.app.serial.send.side_effect = lambda *args: events.append('ready')
        self.app.running = False
        with patch.object(service.os, 'name', 'posix'):
            self.app.run()
        self.assertEqual(events, ['qr', 'material', 'ready'])
        self.scanner.close.assert_called_once()
        self.cameras.close.assert_called_once()

    def test_maintenance_duplicate_returns_cached_reply(self):
        with patch.object(service, 'handle_color_calibration', return_value=b'reply') as handler:
            self.app.handle_command('~0001112')
            self.app.handle_command('~0001112')
        handler.assert_called_once_with(self.cameras, '~0001112')
        self.assertEqual(self.port.write.call_count, 2)

    def test_pause_releases_devices_and_keeps_service_alive(self):
        self.app.handle_command('g')
        self.assertTrue(self.app.paused and self.app.running)
        self.scanner.close.assert_called_once()
        self.cameras.close.assert_called_once()
        self.port.close.assert_called_once()


class DeviceBoundaryTests(unittest.TestCase):
    def test_material_and_station_share_one_warmed_camera(self):
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, object())
        cameras = Cameras()
        with patch('vision_capture.open_camera', return_value=capture) as open_camera:
            self.assertIs(cameras.material(), capture)
            with patch('vision_capture.os.getenv', return_value='csi:0'):
                self.assertIs(cameras.ring((1920, 1080)), capture)
                self.assertIs(cameras.material(), capture)
        open_camera.assert_called_once()
        self.assertEqual(capture.read.call_count, 12)
        cameras.close()
        capture.release.assert_called_once()

    def test_command_parser_retains_split_lines_and_adjacent_commands(self):
        port = Mock(in_waiting=7)
        port.read.side_effect = [b'~000111', b'2\nq1jk', b'en', b'd']
        link = VisionSerial(port)
        self.assertIsNone(link.receive())
        self.assertEqual(link.receive(), '~0001112')
        port.in_waiting = 0
        self.assertEqual([link.receive() for _ in range(4)], ['q', '1', 'j', 'k'])
        port.in_waiting = 2
        self.assertIsNone(link.receive())
        self.assertEqual(link.receive(), 'end')

    def test_split_pending_mask_is_one_complete_command(self):
        port = Mock(in_waiting=2)
        port.read.side_effect = [b'&0', b'5\nq']
        link = VisionSerial(port)
        self.assertIsNone(link.receive())
        self.assertEqual(link.receive(), '&05')
        port.in_waiting = 0
        self.assertEqual(link.receive(), 'q')

    def test_response_frame_preserves_fixed_size_and_checksum(self):
        port = Mock()
        link = VisionSerial(port)
        link.send('A' * 30, ord('E'))
        packet = port.write.call_args.args[0]
        self.assertEqual(len(packet), 19)
        self.assertEqual(packet[0], 255)
        self.assertEqual(packet[-1], 254)
        checksum = 0
        for byte in packet[1:-1]:
            checksum ^= byte
        self.assertEqual(checksum, 0)
        self.assertEqual(packet[2:17], b'A' * 15)


if __name__ == '__main__':
    unittest.main()
