import struct
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import qr_capture


class QrExposureTests(unittest.TestCase):
    def setUp(self):
        nonblock = patch.object(qr_capture.os, 'O_NONBLOCK', 2048, create=True)
        nonblock.start()
        self.addCleanup(nonblock.stop)

    @patch.dict(qr_capture.os.environ, SWUST_QR_EXPOSURE_US='0')
    def test_auto_exposure_is_set_without_manual_shutter(self):
        controls = {}
        def ioctl(fd, request, data, *args):
            self.assertEqual(fd, 7)
            control, value = struct.unpack('Ii', data)
            if request == qr_capture.SET_CONTROL:
                controls[control] = value
            else:
                struct.pack_into('Ii', data, 0, control, controls[control])
        fake = SimpleNamespace(ioctl=Mock(side_effect=ioctl))
        with patch.dict(sys.modules, {'fcntl': fake}), \
             patch('qr_capture.os.open', return_value=7) as opened, \
             patch('qr_capture.os.close') as closed:
            result = qr_capture.configure_qr_exposure('/dev/v4l/by-path/qr-video-index0')
        self.assertIsNone(result['exposure_us']); self.assertTrue(result['auto_exposure'])
        self.assertNotIn(qr_capture.EXPOSURE_ABSOLUTE, controls)
        self.assertEqual(controls[qr_capture.EXPOSURE_AUTO], 3)
        self.assertEqual(controls[qr_capture.EXPOSURE_AUTO_PRIORITY], 0)
        self.assertEqual(opened.call_args[0][0], '/dev/v4l/by-path/qr-video-index0')
        closed.assert_called_once_with(7)

    def test_manual_shutter_is_verified(self):
        controls = {}
        def ioctl(fd, request, data, *args):
            control, value = struct.unpack('Ii', data)
            if request == qr_capture.SET_CONTROL:
                controls[control] = value
            else:
                struct.pack_into('Ii', data, 0, control, controls[control])
        with patch.dict(sys.modules, {'fcntl': SimpleNamespace(ioctl=ioctl)}), patch.dict(qr_capture.os.environ, SWUST_QR_EXPOSURE_US='1000'), patch('qr_capture.os.open', return_value=7), patch('qr_capture.os.close'):
            result = qr_capture.configure_qr_exposure('/dev/video1')
        self.assertEqual(controls[qr_capture.EXPOSURE_AUTO], 1)
        self.assertEqual(controls[qr_capture.EXPOSURE_ABSOLUTE], 10)
        self.assertEqual(result['exposure_us'], 1000)
        self.assertFalse(result['auto_exposure'])

    def test_failed_readback_is_not_reported_as_success(self):
        def ioctl(fd, request, data, *args):
            if request == qr_capture.GET_CONTROL:
                control = struct.unpack_from('I', data)[0]
                struct.pack_into('Ii', data, 0, control, 0)
        with patch.dict(sys.modules, {'fcntl': SimpleNamespace(ioctl=ioctl)}), \
             patch('qr_capture.os.open', return_value=7), \
             patch('qr_capture.os.close') as closed:
            with self.assertRaisesRegex(ValueError, 'QR EXPOSURE'):
                qr_capture.configure_qr_exposure('/dev/v4l/by-path/qr-video-index0')
        closed.assert_called_once_with(7)

    def test_other_camera_is_not_changed(self):
        with patch.dict(sys.modules, {'fcntl': SimpleNamespace()}), \
             patch('qr_capture.os.open') as opened:
            with self.assertRaises(ValueError):
                qr_capture.configure_qr_exposure('csi:0')
        opened.assert_not_called()


if __name__ == '__main__':
    unittest.main()
