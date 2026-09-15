"""Synthetic checks for test-bench coordinates, stability and evidence."""
import unittest
from unittest.mock import patch
import cv2
import numpy as np
from recognition import Recognizer, RecognitionError
from visual_debug import camera_source, inspect_frame, TestState, tile
import camera_preview
import recognition
import visual_debug


class VisualDebugTests(unittest.TestCase):
    def test_usb_gstreamer_decodes_and_converts_without_forced_size(self):
        source, backend = camera_source('1', 'usb', (640, 480), usb_backend='gstreamer')
        self.assertEqual(backend, cv2.CAP_GSTREAMER)
        self.assertIn('device="/dev/video1"', source)
        self.assertIn('decodebin ! videoconvert', source)
        self.assertIn('format=(string)BGR', source)
        self.assertNotIn('width=', source)
        self.assertNotIn('framerate=', source)

    def test_usb_preview_does_not_set_properties_or_exit_on_visible(self):
        from contextlib import ExitStack
        from unittest.mock import Mock
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, np.full((480, 640, 3), (20, 80, 160), np.uint8))
        with ExitStack() as stack:
            stack.enter_context(patch('sys.argv', ['visual_debug.py', '--camera', '1', '--usb-backend', 'gstreamer']))
            stack.enter_context(patch.object(cv2, 'VideoCapture', return_value=capture))
            for name in ['namedWindow', 'resizeWindow', 'moveWindow', 'setMouseCallback', 'imshow', 'destroyAllWindows']:
                stack.enter_context(patch.object(cv2, name))
            visible = stack.enter_context(patch.object(cv2, 'getWindowProperty', return_value=-1))
            stack.enter_context(patch.object(cv2, 'waitKey', side_effect=[-1, ord('q')]))
            visual_debug.main()
        capture.set.assert_not_called()
        visible.assert_not_called()
        self.assertEqual(capture.read.call_count, 2)
        capture.release.assert_called_once()

    def test_preview_does_not_change_recognition_frame(self):
        class Capture:
            def read(self):
                return True, frame
        frame = np.zeros((20, 20, 3), np.uint8)
        with patch.object(camera_preview, 'show_frame') as show:
            ok, actual = camera_preview.read_camera(Capture())
            self.assertTrue(ok)
            self.assertIs(actual, frame)
            self.assertIs(show.call_args.args[0], frame)

    def test_scan_preview_callback_and_exit_release_camera(self):
        class Capture:
            released = False
            def isOpened(self): return True
            def read(self): return True, np.zeros((20, 20, 3), np.uint8)
            def release(self): self.released = True
        capture = Capture()
        with patch.object(cv2, 'VideoCapture', return_value=capture):
            with self.assertRaises(KeyboardInterrupt):
                recognition.scan_camera('K', on_frame=lambda frame: self.stop_preview())
        self.assertTrue(capture.released)

    @staticmethod
    def stop_preview():
        raise KeyboardInterrupt

    def test_csi_uses_argus_and_requested_output_size(self):
        source, backend = camera_source('/dev/video0', 'csi', (1920, 1080), 1, 30, 2)
        self.assertEqual(backend, cv2.CAP_GSTREAMER)
        self.assertIn('nvarguscamerasrc sensor-id=1', source)
        self.assertIn('width=(int)1920, height=(int)1080', source)
        self.assertIn('flip-method=2', source)
        self.assertIn('max-buffers=1 drop=true sync=false', source)
        self.assertNotIn('/dev/video0', source)

    def test_usb_preserves_device_node(self):
        self.assertEqual(camera_source('/dev/video1', 'usb', (640, 480))[0], '/dev/video1')
        self.assertEqual(camera_source('1', 'usb', (640, 480))[0], 1)

    def test_material_center_uses_full_frame_coordinates(self):
        frame = np.full((480, 640, 3), 255, np.uint8)
        cv2.rectangle(frame, (120, 100), (160, 140), (0, 0, 255), -1)
        sample = inspect_frame(frame, (100, 80, 100, 100), 'material_center', Recognizer(), '1')
        self.assertEqual(sample['found']['center'], [140, 120])
        self.assertEqual(sample['found']['value'], '014001201')
        self.assertEqual(sample['mask'].shape, (100, 100))

    def test_multiple_materials_refused(self):
        frame = np.full((200, 200, 3), 255, np.uint8)
        cv2.rectangle(frame, (20, 20), (60, 60), (0, 0, 255), -1)
        cv2.rectangle(frame, (120, 120), (160, 160), (0, 0, 255), -1)
        self.assertIsNone(inspect_frame(frame, None, 'material_center', Recognizer(), '1')['found'])

    def test_center_drift_does_not_accumulate_to_pass(self):
        state = TestState()
        state.start('station_coarse', 12)
        for x in [100, 104, 108, 112, 116]:
            state.accept(dict(mode='station_coarse', color='1', packet_type='P',
                              found=dict(value=f'{x:04}01002', center=[x, 100])))
        self.assertTrue(state.active)
        self.assertIsNone(state.packet)
        for x in [116]*5:
            state.accept(dict(mode='station_coarse', color='1', packet_type='P',
                              found=dict(value=f'{x:04}01002', center=[x, 100])))
        self.assertFalse(state.active)
        self.assertEqual(len(state.packet), 19)

    def test_long_result_kept_but_packet_rejected(self):
        state = TestState()
        state.start('text', 12)
        sample = dict(mode='text', color='1', packet_type='T', found=dict(value='字'*6))
        for _ in range(3):
            state.accept(sample)
        self.assertIn('RESULT TOO LONG', state.status)
        self.assertIsNone(state.packet)
        self.assertEqual(state.sample['found']['value'], '字'*6)
        state.reset()
        self.assertIsNone(state.sample)

    def test_station_rejects_wrong_actual_resolution_and_roi(self):
        with self.assertRaisesRegex(RecognitionError, 'STATION SIZE'):
            inspect_frame(np.zeros((480, 640, 3), np.uint8), None, 'station_fine', Recognizer(), '1')
        with self.assertRaisesRegex(RecognitionError, 'clear ROI'):
            inspect_frame(np.zeros((480, 640, 3), np.uint8), (0, 0, 100, 100), 'station_coarse', Recognizer(), '1')

    def test_letterbox_mapping_and_gray_tile(self):
        canvas = np.zeros((940, 1280, 3), np.uint8)
        left, top, w, h, fw, fh = tile(canvas, np.full((480, 640), 200, np.uint8), 0, 0, 'GRAY')
        self.assertEqual((fw, fh), (640, 480))
        self.assertGreaterEqual(top, 28)
        self.assertLessEqual(top+h, 360)
        self.assertTrue(np.all(canvas[top:top+h, left:left+w] == 200))


if __name__ == '__main__':
    unittest.main(verbosity=2)
