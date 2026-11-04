"""Check persisted HMI events against the actual firmware parser and bridge."""
import functools
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from build_panel import panel_simulator

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE/'tmp/tjc-usart-hmi-toolchain'))
from usarthmi.hmi_inspect import inspect_hmi
from usarthmi.page_format import parse_page_data


class ScreenTests(unittest.TestCase):
    def setUp(self):
        path = BASE/'hmi/SmartTransport_TJC3224_MAP21_COLORCAL_MEMFIX.HMI'
        raw = path.read_bytes()
        entry = next(e for e in inspect_hmi(path).entries if e.name == '0.pa')
        self.panel = panel_simulator(parse_page_data(raw[entry.data_offset:entry.data_offset+entry.length]))()
        self.page = parse_page_data(raw[entry.data_offset:entry.data_offset+entry.length])

    def test_screen_start_preserved_without_mechanical_tuning(self):
        blocks = {b.objname: b for b in self.page.blocks}
        self.assertIn('b29', blocks)
        self.assertIn('cfgkind=3', blocks['b29'].event_tokens)
        self.assertEqual(blocks['b52'].get_field('txt').value.decode('utf-8'), '重启Jetson')
        self.panel.event('b0')
        self.panel.reply(1)
        self.panel.event('b29')
        self.assertEqual(self.panel.tx[-12], 3)
        self.panel.event('b30')
        self.assertFalse(self.panel.visible['b29'])

    def test_text_buffers_fit_initial_dynamic_and_stm32_labels(self):
        import json
        capacities = {b.objname: int.from_bytes(b.get_field('txt_maxl').value, 'little')
                      for b in self.page.blocks if b.get_field('txt_maxl') is not None}
        for block in self.page.blocks:
            if block.objname in capacities:
                self.assertLessEqual(len(block.get_field('txt').value), capacities[block.objname])
            for token in block.event_tokens:
                if '.txt="' in token and not token.startswith('if('):
                    target, literal = token.split('=', 1)
                    self.assertLessEqual(len(json.loads(literal).encode('utf-8')), capacities[target.split('.')[0]])
        self.assertLessEqual(len('Q100% C100% COLOR6'), capacities['t16'])
        self.assertLess(sum(capacities['b'+str(i)] for i in range(30, 39))+sum(
            capacities['b'+str(i)] for i in range(39, 52))+sum(capacities['t'+str(i)] for i in range(13, 17)), 512)

    def transmit(self, action):
        raw = bytes(self.panel.tx)
        self.panel.tx.clear()
        value = self.panel.values
        expected = bytes([167, 4, 4])+value['calseq'].to_bytes(2, 'little')+action.to_bytes(2, 'little')
        expected += bytes([value['calgroup']])+value['calcolor'].to_bytes(4, 'little')
        expected += bytes([functools.reduce(int.__xor__, expected), 122])
        self.assertEqual(raw, expected)
        return value['calseq']

    def test_reboot_double_confirmation_checked_packet_and_busy_lock(self):
        p = self.panel
        p.event('b30'); self.transmit(1)
        p.event('b52')
        self.assertEqual(bytes(p.tx), b'')
        self.reply(1)
        p.event('b52')
        self.assertEqual(bytes(p.tx), b'')
        p.event('b33')  # changing settings cancels confirmation
        p.event('b52')
        self.assertEqual(bytes(p.tx), b'')
        p.event('b52')
        data = bytes(p.tx)
        self.assertEqual(data[:3], bytes([167,4,5]))
        self.assertEqual(data[5:12], bytes([1,0,1,0,0,0,0]))
        self.assertEqual(data[12], functools.reduce(int.__xor__, data[:12]))
        self.assertEqual(data[13], 122)
        p.event('b52')
        self.assertEqual(bytes(p.tx), data)
        self.assertFalse(p.values['cfgok'])

    def reply(self, state, sequence=None, error=0):
        p = self.panel
        p.values.update(calack=p.values['calseq'] if sequence is None else sequence,
                        calstate=state, calerror=error)
        p.event('b47', 'codesdown-', True)

    def test_sampling_lock_stale_reply_save_and_reconfirm(self):
        p = self.panel
        p.event('b30')
        sequence = self.transmit(1)
        self.assertEqual(p.values['calview'], 1)
        self.assertFalse(p.visible['b0'])
        self.assertFalse(p.enabled['b39'])
        self.assertEqual(p.values['b42.txt'], '重发')
        p.event('b42')
        self.assertEqual(self.transmit(1), sequence)
        p.event('b38')
        self.assertEqual(p.values['calcolor'], 1)
        self.reply(1, sequence-1)
        self.assertEqual(p.values['calpending'], 1)
        self.reply(1)
        for i in range(1, 7):
            p.event('b'+str(32+i))
            p.event('b39'); self.transmit(2); self.reply(2)
            p.event('b40'); self.transmit(3); self.reply(3)
        p.event('b41'); self.transmit(4); self.reply(4)
        self.assertEqual(p.values['calview'], 0)
        self.assertTrue(p.visible['b0'])
        self.assertEqual(p.values['cfgok'], 0)
        self.assertEqual(p.tx[2], 0)  # route edit, not a start snapshot
        self.assertEqual(p.values['t3.txt'], '标定已保存')

    def test_default_double_tap_tune_errors_and_cancel(self):
        p = self.panel
        p.event('b30'); self.transmit(1); self.reply(1)
        p.event('b32')
        self.assertEqual(p.values['calgroup'], 2)
        p.event('b46')
        self.assertEqual(bytes(p.tx), b'')
        self.assertEqual(p.values['b46.txt'], '再次点击')
        p.event('b46'); self.transmit(6); self.reply(6)
        for expected in ('H±6', 'H±10', 'H±3'):
            p.event('b43'); self.transmit(7); self.reply(7)
            self.assertEqual(p.values['b43.txt'], expected)
        p.event('b39'); self.transmit(2); self.reply(10, error=10)
        self.assertEqual(p.values['calview'], 1)
        self.assertTrue(p.enabled['b42'])
        p.event('b42'); self.transmit(5); self.reply(5)
        self.assertEqual(p.values['calview'], 0)

    def test_running_cannot_enter_and_route_freeze_ignored_in_calibration(self):
        p = self.panel
        p.values['runlock'] = 1
        p.event('b30')
        self.assertEqual(p.values['calview'], 0)
        self.assertEqual(bytes(p.tx), b'')
        p.values['runlock'] = 0
        p.event('b30'); self.transmit(1)
        p.values['cfgok'] = 1
        p.reply(3, nonce=25)
        self.assertEqual(p.values['runlock'], 0)
        self.assertEqual(bytes(p.tx), b'')


class FirmwareTests(unittest.TestCase):
    def test_real_parser_bridge_recovery_and_matching_reply(self):
        code = (BASE/'firmware/app/main.c').read_text(encoding='utf-8')
        uart = (BASE/'firmware/drivers/vision_uart/uart6_ckp.c').read_text(encoding='utf-8')
        header = (BASE/'firmware/drivers/vision_uart/uart6_ckp.h').read_text(encoding='utf-8')
        packet = header[header.index('typedef struct'):header.index('} HMI_RoutePacket;')+len('} HMI_RoutePacket;')]
        globals_code = uart[uart.index('#define HMI_CONFIG_HEAD'):uart.index('/********')]
        parser = uart[uart.index('void HMI_ProcessRxByte'):uart.index('/* ROUTE_RX_TEST_END */')]
        sys.path.insert(0,str(BASE/'firmware/tests'))
        from source_for_tests import c_function
        import re
        bridge = re.search(r'typedef struct \{[^{}]*\} CalibrationBridge;',code).group(0)
        bridge += '\n'.join(c_function(code,n) for n in ('cal_request','cal_hex','cal_receive','cal_tick'))
        suite = r'''
static void frame(uint8_t action,uint8_t group,uint8_t color) {
    uint8_t p[14]={167,4,4,52,18,0,0,0,0,0,0,0,0,122},i;
    p[5]=action;p[7]=group;p[8]=color;
    for(i=0;i<12;++i) p[12]^=p[i];
    for(i=0;i<14;++i) HMI_ProcessRxByte(p[i]);
}
static uint8_t reply(CalibrationBridge *s,uint16_t seq,char event,uint8_t group,uint8_t color) {
    uint8_t p[32];snprintf((char *)p,sizeof(p),"%04X%c%u%u0990980",seq,event,group,color);
    return cal_receive(s,p);
}
static void maintenance(uint8_t action,uint8_t mask) {
    uint8_t p[14]={167,4,5,1,0,0,0,1,0,0,0,0,0,122},i;
    p[5]=action;p[8]=mask;
    for(i=0;i<12;++i) p[12]^=p[i];
    for(i=0;i<14;++i) HMI_ProcessRxByte(p[i]);
}
int main(void) {
    CalibrationBridge s={0};unsigned i;
    frame(1,1,1);assert(hmi_config_ready && hmi_packet.kind==4 && hmi_packet.token==1);
    assert(cal_request(&s,(const HMI_RoutePacket *)&hmi_packet)==1 && s.active && s.pending);
    assert(!reply(&s,0x1233,'A',1,1) && s.pending);
    assert(!reply(&s,0x1234,'A',2,1) && s.pending);
    assert(!reply(&s,0x1234,'W',1,1) && s.pending);
    assert(reply(&s,0x1234,'A',1,1) && s.active && !s.pending && s.state==1);
    frame(2,2,6);assert(cal_request(&s,(const HMI_RoutePacket *)&hmi_packet)==1);
    for(i=0;i<399;++i) assert(!cal_tick(&s));
    assert(cal_tick(&s) && s.active && !s.pending && s.error==10);
    assert(!reply(&s,0x1234,'P',2,6));
    frame(5,2,6);assert(cal_request(&s,(const HMI_RoutePacket *)&hmi_packet)==1);
    assert(reply(&s,0x1234,'X',2,6) && !s.active);
    assert(cal_request(&s,(const HMI_RoutePacket *)&hmi_packet)==3 && !s.active); /* lost screen ACK */
    frame(2,1,1);assert(cal_request(&s,(const HMI_RoutePacket *)&hmi_packet)==2 && s.error==3);
    hmi_config_ready=0;frame(10,1,1);assert(!hmi_config_ready);
    frame(1,3,1);assert(!hmi_config_ready);
    frame(1,1,7);assert(!hmi_config_ready);
    frame(1,1,1);assert(hmi_config_ready); /* sliding-window recovery */
    hmi_config_ready=0;maintenance(2,0);assert(!hmi_config_ready);
    maintenance(1,1);assert(!hmi_config_ready);
    maintenance(1,0);assert(hmi_config_ready && hmi_packet.kind==5);
    hmi_config_ready=0;hmi_config_locked=1;maintenance(1,0);assert(!hmi_config_ready);
    frame(1,1,1);assert(!hmi_config_ready);
    return 0;
}
'''
        source = '#include <stdint.h>\n#include <stdio.h>\n#include <assert.h>\n'+'\n'.join((packet, globals_code, parser, bridge, suite))
        with tempfile.TemporaryDirectory(dir=str(BASE/'tmp')) as directory:
            path = Path(directory)/'cal.c'
            exe = Path(directory)/'cal.exe'
            path.write_text(source)
            subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror', str(path), '-o', str(exe)], check=True)
            subprocess.run([str(exe)], check=True)
        self.assertIn('(calibration.active || screen_imu_hold)?255:prestart_tick', code)
        self.assertIn('else if(!calibration.active && !screen_imu_hold)', code)


if __name__ == '__main__':
    unittest.main(verbosity=2)
