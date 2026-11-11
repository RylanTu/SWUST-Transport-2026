"""不访问设备：定位相机UVC控制与GStreamer分离。"""
import struct,sys,unittest
from unittest.mock import Mock,patch
import recognition as r
import qr_capture as q
class ControlsTests(unittest.TestCase):
    def test_gstreamer_never_sets_unsupported_properties(self):
        cap=Mock();cap.set.return_value=False
        with patch('qr_capture.configure_positioning_controls') as controls:
            r.apply_camera_controls(cap,'ring',device='/dev/video0')
            controls.assert_called_once()
            cap.set.assert_not_called()
    def test_control_readback_and_fd_close(self):
        values={}
        def ioctl(fd,op,data,*args):
            key,value=struct.unpack('Ii',data)
            if op==q.SET_CONTROL:values[key]=value
            else:data[:]=struct.pack('Ii',key,values[key])
        with patch.dict(sys.modules,{'fcntl':Mock(ioctl=ioctl)}),patch.object(q.os,'O_NONBLOCK',2048,create=True),patch.object(q.os,'open',return_value=42),patch.object(q.os,'close') as close:
            q.configure_positioning_controls('/dev/video0',4500)
            self.assertEqual(values[q.EXPOSURE_AUTO],3)
            self.assertEqual(values[0x0098091A],4500)
            close.assert_called_once_with(42)
    def test_gripper_manual_exposure_uses_uvc_readback(self):
        values={}
        def ioctl(fd,op,data,*args):
            key,value=struct.unpack('Ii',data)
            if op==q.SET_CONTROL:values[key]=value
            else:data[:]=struct.pack('Ii',key,values[key])
        with patch.dict(sys.modules,{'fcntl':Mock(ioctl=ioctl)}), \
             patch.dict(q.os.environ,{'SWUST_GRIPPER_EXPOSURE_US':'1200'}), \
             patch.object(q.os,'O_NONBLOCK',2048,create=True), \
             patch.object(q.os,'open',return_value=42),patch.object(q.os,'close'):
            r.apply_camera_controls(Mock(),'material',device='/dev/video0')
            self.assertEqual(values[q.EXPOSURE_AUTO],1)
            self.assertEqual(values[q.EXPOSURE_ABSOLUTE],12)
            values.clear()
            r.apply_camera_controls(Mock(),'ring',device='/dev/video2')
            self.assertEqual(values[q.EXPOSURE_AUTO],3)
            self.assertNotIn(q.EXPOSURE_ABSOLUTE,values)
    def test_mismatched_readback_is_not_silently_accepted(self):
        with patch.dict(sys.modules,{'fcntl':Mock()}),patch.object(q.os,'O_NONBLOCK',2048,create=True),patch.object(q.os,'open',return_value=42),patch.object(q.os,'close') as close:
            with self.assertRaisesRegex(ValueError,'UVC CONTROL'):
                q.configure_positioning_controls('/dev/video0')
            close.assert_called_once_with(42)
    def test_failed_control_releases_pipeline(self):
        cap=Mock()
        with patch.object(r.os,'name','posix'),patch.object(r.cv2,'VideoCapture',return_value=cap),patch('qr_capture.configure_positioning_controls',side_effect=OSError('control failed')):
            with self.assertRaises(OSError):r.open_camera('/dev/video0',group='ring')
        cap.release.assert_called_once()
    def test_ring_warms_only_new_capture(self):
        from vision_capture import Cameras
        cap=Mock();cap.read.return_value=(True,object())
        with patch('vision_capture.open_camera',return_value=cap):
            cameras=Cameras();self.assertIs(cameras.ring((1920,1080)),cap)
            self.assertEqual(cap.read.call_count,4)
            cameras.ring((1920,1080));self.assertEqual(cap.read.call_count,4)
    def test_gripper_switches_auto_to_short_exposure_once(self):
        from vision_capture import Cameras
        cameras=Cameras()
        with patch.dict(q.os.environ,{'SWUST_GRIPPER_PHASE_EXPOSURE':'1',
                                      'SWUST_GRIPPER_EXPOSURE_US':'1200',
                                      'SWUST_GRIPPER_BLUE_EXPOSURE_US':'1800'}), \
             patch('qr_capture.configure_positioning_controls') as control:
            self.assertTrue(cameras.set_material_exposure(overview=True))
            self.assertFalse(cameras.set_material_exposure(overview=True))
            self.assertTrue(cameras.set_material_exposure(overview=False))
            self.assertTrue(cameras.set_material_exposure(overview=False,color=3))
        self.assertEqual([call[1]['exposure_us'] for call in control.call_args_list],[0,1200,1800])
    def test_bad_warmup_releases_for_next_request(self):
        from vision_capture import Cameras
        cap=Mock();cap.read.return_value=(False,None)
        with patch('vision_capture.open_camera',return_value=cap):
            cameras=Cameras()
            with self.assertRaisesRegex(r.RecognitionError,'WARMUP'):cameras.ring((1920,1080))
            self.assertIsNone(cameras.ring_capture)
            cap.release.assert_called_once()
if __name__=='__main__':unittest.main()
