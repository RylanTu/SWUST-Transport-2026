"""预热只开相机：不返回位置，不要求提前加载标定，不连接设备。"""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from motion_station_entry import make_service

class PrewarmTests(unittest.TestCase):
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
