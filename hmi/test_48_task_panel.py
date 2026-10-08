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
        path = BASE / 'hmi/SmartTransport_4_8_IMU_COMPACT.HMI'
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

    def test_switches_keep_background_and_only_refresh_changed_controls(self):
        class CountVisibility(dict):
            writes = 0
            def __setitem__(self, key, value):
                self.writes += 1
                super().__setitem__(key, value)
        panel=self.Panel()
        panel.visible=CountVisibility(panel.visible)
        panel.event('b30')
        self.assertTrue(panel.visible['t30'])
        self.assertTrue(panel.visible['t31'])
        self.assertFalse(panel.visible['t40'])
        panel.visible.writes=0
        panel.event('b39','codesdown-',True)
        self.assertEqual(panel.visible.writes,0)
        panel.event('b32')
        self.assertTrue(panel.visible['t30'])
        self.assertTrue(panel.visible['t40'])
        self.assertFalse(panel.visible['t31'])
        self.assertLessEqual(panel.visible.writes,18)
        panel.visible.writes=0
        panel.event('b34')
        self.assertTrue(panel.visible['t30'])
        self.assertTrue(panel.visible['t31'])
        self.assertLessEqual(panel.visible.writes,18)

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

    def test_imu_button_emits_enter_confirm_exit_without_else(self):
        self.assertFalse(any(token.strip() == 'else'
                             for block in self.blocks.values() for token in block.event_tokens))
        panel = self.Panel()
        for token, state in ((3, 1), (1, 2), (2, 0)):
            before = len(panel.tx)
            panel.event('b40')
            frame = bytes([0xA7, 4, 6]) + panel.values['imuseq'].to_bytes(2, 'little') + \
                token.to_bytes(2, 'little') + bytes([1, 0, 0, 0, 0])
            self.assertEqual(len(panel.tx), before + 14)
            self.assertEqual(panel.tx[-14:], frame + bytes([functools.reduce(int.__xor__, frame), 0x7A]))
            self.assertEqual(panel.values['imuconfirm'], state)
        panel.values['runlock'] = 1
        before = len(panel.tx)
        panel.event('b40')
        self.assertEqual(len(panel.tx), before)

    def test_four_large_task_fields_and_counters_exist(self):
        for name in ('t31','t32','t33','t34'):
            block = self.blocks[name]
            self.assertEqual(int.from_bytes(block.get_field('font').value,'little'),0)
            self.assertEqual(int.from_bytes(block.get_field('h').value,'little'),128)
        for name in ('t35','t40','t41','t42','b36'):
            self.assertIn(name,self.blocks)

    def test_compact_fonts_keep_all_labels_and_event_text_pixels(self):
        from usarthmi.zi_font import extract_zi_fonts_from_hmi
        path=BASE/'hmi/SmartTransport_4_8_IMU_COMPACT.HMI'
        donor=Path(r'C:\Users\Rylan\Downloads\4.8.HMI')
        fonts=extract_zi_fonts_from_hmi(path.read_bytes(),inspect_hmi(path).entries)
        originals=extract_zi_fonts_from_hmi(donor.read_bytes(),inspect_hmi(donor).entries)
        self.assertLess(sum(len(font.raw) for font in fonts.values()),3*1024*1024)
        self.assertLess(path.stat().st_size,10*1024*1024)
        labels=[]
        for block in self.blocks.values():
            field=block.get_field('txt')
            if field: labels.append((block.objname,field.value.decode('utf-8')))
            for token in block.event_tokens:
                match=re.fullmatch(r'(\w+)\.txt="([^"]*)"',token)
                if match: labels.append(match.groups())
        labels += [('t31','0123456789')]
        for name,text in labels:
            font_id=int.from_bytes(self.blocks[name].get_field('font').value,'little')
            for char in text:
                if char in '\r\n': continue
                point=fonts[font_id]._map_char_to_codepoint(char)
                self.assertEqual(fonts[font_id].glyphs[point],originals[font_id].glyphs[point],
                                 (name,char,font_id))


if __name__ == '__main__':
    unittest.main()
