"""Verify reboot requests and failures without rebooting any device."""
import ast
from pathlib import Path
import subprocess
import unittest
from unittest.mock import Mock, patch
from SWUST2026 import VisionService


class RebootTests(unittest.TestCase):
    def test_device_reboot_and_failure_reply(self):
        for error in (None, OSError('permission'), subprocess.TimeoutExpired('systemctl', 10)):
            port=Mock();app=VisionService(port,Mock(),Mock());app.serial.send=Mock()
            with patch('SWUST2026.subprocess.run',side_effect=error) as run:
                app.handle_command('!')
            run.assert_called_once_with(['/bin/systemctl','reboot'],check=True,timeout=10)
            port.flush.assert_called_once()
            self.assertEqual(app.serial.send.call_args_list[0].args,('rebooting',83))
            self.assertEqual(app.serial.send.call_count,1 if error is None else 2)
            if error is not None:
                self.assertEqual(app.serial.send.call_args.args,('REBOOT FAILED',69))



if __name__ == '__main__':
    unittest.main()
