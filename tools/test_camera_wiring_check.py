import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import camera_wiring_check as ui
import jetson_camera_probe as probe


class WiringTests(unittest.TestCase):
    def test_swap_reports_both_required_ports(self):
        roles = list(ui.ROLES)
        text = ui.wiring_advice({ui.ROLES[roles[0]]: roles[1], ui.ROLES[roles[1]]: roles[0]})
        self.assertIn(ui.ROLES[roles[0]].split('/')[-1], text)
        self.assertIn(ui.ROLES[roles[1]].split('/')[-1], text)
        self.assertEqual(text.count('应接到'), 2)

    def test_duplicate_assignment_rejected(self):
        with self.assertRaises(ValueError):
            ui.wiring_advice({'a': '扫码', 'b': '扫码'})

    def test_no_assignment_does_not_guess(self):
        with self.assertRaises(ValueError): ui.wiring_advice({'a': '待确认'})

    def test_correct_wiring(self):
        text = ui.wiring_advice({path: role for role, path in ui.ROLES.items()})
        self.assertEqual(text.count('接口正确'), 3)

    def test_busy_camera_is_not_opened(self):
        with patch.object(probe, 'inventory', return_value=[{'path':'/dev/video9'}]), \
             patch.object(probe.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0)) as run:
            with self.assertRaisesRegex(RuntimeError, '正在使用'):probe.preview('/dev/video9')
            self.assertEqual(run.call_count, 1)
            self.assertEqual(run.call_args.args[0][0], 'fuser')

    def test_unknown_path_rejected_before_capture(self):
        with patch.object(probe, 'inventory', return_value=[]), patch.object(probe.subprocess, 'run') as run:
            with self.assertRaises(ValueError):probe.preview('/etc/passwd')
            run.assert_not_called()

    def test_capture_is_bounded_and_backend_noise_is_ignored(self):
        result = subprocess.CompletedProcess([], 0, b'backend message\n{"ok":true,"jpeg":"abc"}\n', b'')
        with patch.object(probe, 'inventory', return_value=[{'path':'/dev/video9'}]), \
             patch.object(probe.subprocess, 'run', side_effect=[subprocess.CompletedProcess([],1),result]) as run:
            self.assertTrue(probe.preview('/dev/video9')['ok'])
            self.assertEqual(run.call_args.kwargs['timeout'], 8)


if __name__ == '__main__':unittest.main()
