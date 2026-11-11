"""预热只开相机：不返回位置，不要求提前加载标定，不连接设备。"""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from motion_station_entry import make_service

class PrewarmTests(unittest.TestCase):
    def test_gripper_prewarm_is_silent_and_active_session_is_not_interrupted(self):
        with patch('SWUST2026.VisionService.__init__', return_value=None), patch('SWUST2026.VisionService.serial', Mock(), create=True):
            service=make_service(Mock())
            service.cameras=Mock();service.serial=Mock();service.dynamic=None
            service.handle_command('p')
            service.cameras.prepare_material.assert_called_once()
            service.serial.send.assert_not_called()
            service.dynamic=Mock(session=12)
            service.handle_command('p');service.handle_command('w')
            service.dynamic.cancel.assert_not_called()
            service.cameras.prepare_material.assert_called_once()
            service.cameras.close_material.assert_not_called()

    def test_material_preheat_has_one_reader_and_closes_station_first(self):
        from vision_capture import Cameras
        cameras=Cameras();events=[]
        cameras.station_native=Mock()
        cameras.station_native.release.side_effect=lambda:events.append('station closed')
        cameras.material_capture=Mock()
        with patch('dynamic_pick_service.LatestFrame') as reader:
            reader.side_effect=lambda *args:events.append('reader started') or Mock()
            cameras.prepare_material();cameras.prepare_material()
            self.assertEqual(events,['station closed','reader started'])
            self.assertEqual(reader.call_count,1)
            warm=cameras.material_warm_reader
            cameras.stop_material_warm_reader()
            warm.close.assert_called_once()
            cameras.material_capture.release.assert_not_called()
            self.assertIsNone(cameras.material_warm_reader)

    def test_blocked_reader_prevents_release_and_new_owner(self):
        from vision_capture import Cameras
        cameras=Cameras();capture=Mock();reader=Mock()
        cameras.material_capture=capture;cameras.material_warm_reader=reader
        reader.close.side_effect=RuntimeError('blocked')
        with self.assertRaises(RuntimeError):cameras.close_material()
        capture.release.assert_not_called()
        self.assertIs(cameras.material_warm_reader,reader)

    def test_station_switch_closes_reader_before_device(self):
        from vision_capture import Cameras
        cameras=Cameras();events=[]
        cameras.material_warm_reader=Mock()
        cameras.material_warm_reader.close.side_effect=lambda:events.append('reader')
        cameras.material_capture=Mock()
        cameras.material_capture.release.side_effect=lambda:events.append('device')
        cameras.close_material();cameras.close_material()
        self.assertEqual(events,['reader','device'])
        self.assertIsNone(cameras.material_capture)

    def test_startup_does_not_open_station(self):
        with patch('SWUST2026.VisionService.__init__', return_value=None), patch('SWUST2026.VisionService.serial', Mock(), create=True), patch('station_remote.prepare') as prepare:
            make_service(Mock())
            prepare.assert_not_called()

    def test_prewarm_and_retry_do_not_reply_or_recognize(self):
        with tempfile.TemporaryDirectory() as folder, patch.dict('os.environ', {'SWUST_TRIAL_STATUS':str(Path(folder)/'status.json')}), patch('SWUST2026.VisionService.__init__', return_value=None), patch('SWUST2026.VisionService.serial', Mock(), create=True), patch('station_remote.enabled', return_value=False):
            service=make_service(Mock())
            service.cameras=Mock();service.serial=Mock();service.scanner=Mock()
            service.scanner.snapshot.return_value=(None,None)
            service.scanner.running.return_value=False
            service.task=None;service.held_station=None
            service.handle_command('w')
            service.cameras.ring.assert_called_once_with((1920,1080))
            service.serial.send.assert_not_called()
            service.cameras.ring.side_effect=OSError('offline')
            service.handle_command('w')
            service.serial.send.assert_not_called()
            with patch('station_remote.enabled',return_value=True), patch('station_remote.prepare') as prepare:
                service.handle_command('w');prepare.assert_called_once_with(service.cameras)
            service.serial.send.assert_not_called()

if __name__=='__main__': unittest.main()
