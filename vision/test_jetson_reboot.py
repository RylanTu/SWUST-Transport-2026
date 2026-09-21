"""Verify reboot requests and failures without rebooting any device."""
import ast
from pathlib import Path
import subprocess
import unittest
from unittest.mock import Mock


class RebootTests(unittest.TestCase):
    def test_device_reboot_and_failure_reply(self):
        path = Path(__file__).with_name('SWUST2026.py')
        tree = ast.parse(path.read_text(encoding='utf-8'))
        node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'reboot_jetson')
        for error in (None, OSError('permission'), subprocess.TimeoutExpired('systemctl', 10)):
            send, serial, run = Mock(), Mock(), Mock(side_effect=error)
            engine = Mock(run=run, SubprocessError=subprocess.SubprocessError)
            scope = dict(send_data=send, ser=serial, subprocess=engine, MSG_STATUS=83, MSG_ERROR=69)
            exec(compile(ast.Module(body=[node], type_ignores=[]), '<reboot>', 'exec'), scope)
            scope['reboot_jetson']()
            run.assert_called_once_with(['/bin/systemctl', 'reboot'], check=True, timeout=10)
            serial.flush.assert_called_once()
            self.assertEqual(send.call_args_list[0].args, ('rebooting', 83))
            self.assertEqual(send.call_count, 1 if error is None else 2)
            if error is not None:
                self.assertEqual(send.call_args.args, ('REBOOT FAILED', 69))


if __name__ == '__main__':
    unittest.main()
