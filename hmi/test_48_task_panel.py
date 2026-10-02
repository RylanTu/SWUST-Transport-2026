"""Offline checks of the saved 4.8-inch route/task HMI event program."""
from pathlib import Path
import functools
import re
import sys
import unittest

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / 'tmp/tjc-usart-hmi-toolchain'))
sys.path.insert(0, str(BASE / 'hmi'))
from usarthmi.hmi_inspect import inspect_hmi
from usarthmi.page_format import parse_page_data
from build_panel import panel_simulator
from build_48_task_panel import PANEL_GLOBALS


class NewPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = BASE / 'hmi/SmartTransport_4_8_TASK_ROUTE_LAYOUT.HMI'
        raw = path.read_bytes()
        info = inspect_hmi(path)
        entry = next(e for e in info.entries if e.name == '0.pa')
        page = parse_page_data(raw[entry.data_offset:entry.data_offset+entry.length])
        cls.Panel = panel_simulator(page)
        cls.blocks = {b.objname:b for b in page.blocks}
        program = next(e for e in info.entries if e.name == 'Program.s')
        cls.program = raw[program.data_offset:program.data_offset+program.length].decode('utf-8')

    def test_saved_program_declares_globals_before_startup(self):
        declarations = self.program.split('baud=', 1)[0]
        for name in PANEL_GLOBALS:
            self.assertEqual(len(re.findall(r'\bint\s+'+name+r'=0\b', declarations)), 1, name)

    def test_route_packets_and_views(self):
        panel = self.Panel()
        self.assertTrue(panel.visible['b0'])
        self.assertFalse(panel.visible['t31'])
        panel.event('b2')
        panel.event('b3')
        self.assertEqual((panel.values['sys0'],panel.values['sys1']), (2,1))
        frame = bytes([0xA7,4,0]) + panel.values['cfgseq'].to_bytes(2,'little') + \
                bytes([0,0,2,1,0,0,0])
        self.assertEqual(panel.tx[-14:],frame+bytes([functools.reduce(int.__xor__,frame),0x7A]))
        panel.event('b30')
        self.assertFalse(panel.visible['b0'])
        self.assertTrue(panel.visible['t31'])
        panel.event('b32')
        self.assertTrue(panel.visible['t40'])
        panel.event('b33')
        self.assertTrue(panel.visible['b0'])
        self.assertEqual(panel.values['sys1'], 1)

    def test_reboot_needs_two_taps_and_is_locked_while_running(self):
        panel = self.Panel()
        panel.event('b38')
        self.assertFalse(panel.tx.endswith(bytes([0xA7,4,5])))
        self.assertEqual(panel.values['jetconfirm'], 1)
        before = len(panel.tx)
        panel.event('b38')
        self.assertEqual(len(panel.tx), before+14)
        frame = bytes([0xA7,4,5]) + panel.values['rebootseq'].to_bytes(2,'little') + \
                bytes([1,0,1,0,0,0,0])
        self.assertEqual(panel.tx[-14:],frame+bytes([functools.reduce(int.__xor__,frame),0x7A]))
        self.assertFalse(panel.enabled['b38'])

        running = self.Panel()
        running.values['runlock']=1
        before = len(running.tx)
        running.event('b38')
        self.assertEqual(len(running.tx),before)

        cancelled = self.Panel()
        cancelled.event('b38')
        cancelled.event('b30')
        cancelled.event('b31')
        before = len(cancelled.tx)
        cancelled.event('b38')
        self.assertEqual(len(cancelled.tx),before)

    def test_four_large_task_fields_and_counters_exist(self):
        for name in ('t31','t32','t33','t34'):
            block = self.blocks[name]
            self.assertEqual(int.from_bytes(block.get_field('font').value,'little'),0)
            self.assertEqual(int.from_bytes(block.get_field('h').value,'little'),128)
        for name in ('t35','t40','t41','t42','b36'):
            self.assertIn(name,self.blocks)


if __name__ == '__main__':
    unittest.main()
