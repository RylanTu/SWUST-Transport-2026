"""断流按接收时间验收，不能被同步推理耗时续期；全部使用模拟时钟。"""
import re
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from test_pick_timeout import PickTimeoutTests

class WatchdogTests(unittest.TestCase):
    def test_firmware_matches_vision_budget(self):
        from dynamic_pick_service import COMMAND_GAP_SECONDS
        source = (Path(__file__).parents[1] / 'firmware/app/robot_config.h').read_text(encoding='utf-8-sig')
        milliseconds = int(re.search(r'#define DYNAMIC_GRASP_COMMAND_MS (\d+)U', source)[1])
        self.assertEqual(milliseconds, round(COMMAND_GAP_SECONDS * 1000))
        self.assertEqual(milliseconds, 600)

    def test_short_gap_keeps_session_but_compute_does_not_extend_deadline(self):
        for closing in (False, True):
            for elapsed, cancelled in ((.34, False), (.45, False), (.5, False), (.55, False), (.6, False), (.601, True), (.8, True)):
                with self.subTest(closing=closing, elapsed=elapsed):
                    service = PickTimeoutTests().service(1)
                    service.closing = closing
                    service.close_confirmation = True
                    service.last_command = 10.
                    service.last_dispatch_finished = 10. + elapsed
                    service.cancel = Mock()
                    with patch('dynamic_pick_service.time.monotonic', return_value=10. + elapsed):
                        service.poll()
                    self.assertEqual(service.cancel.called, cancelled)

if __name__ == '__main__':
    unittest.main()
