"""Exercise actual serial parsing/dispatch without cameras, motors or restarts."""
import ast
from binascii import crc_hqx
from pathlib import Path
import re
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

SOURCE=Path(__file__).with_name('SWUST2026.py')

def request(sequence=7):
    body=f'VRST:{sequence:08X}'
    return f'~{body}:{crc_hqx(body.encode(),0xFFFF):04X}'

class RestartCommandTests(unittest.TestCase):
    def scope(self):
        tree=ast.parse(SOURCE.read_text(encoding='utf-8'))
        names={'vision_restart_sequence','SerialInterruptHandler','receive_data'}
        nodes=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names]
        scanner=SimpleNamespace(stop=Mock(),capture_thread=Mock(),decode_thread=Mock())
        scope=dict(re=re,time=SimpleNamespace(time=lambda:0),MovingTaskScanner=lambda:scanner,
                   ser=Mock(),restart_program=Mock(),COLOR_CALIBRATION=SimpleNamespace(active=False),
                   KINDS={},handle_color_calibration=Mock(),send_data=Mock(),MSG_STATUS=83,
                   _serial_pending='',cap=None,cap2=None)
        exec(compile(ast.Module(body=nodes,type_ignores=[]),str(SOURCE),'exec'),scope)
        return scope,scanner

    def test_exact_crc_and_sequence(self):
        scope,_=self.scope();parse=scope['vision_restart_sequence']
        self.assertEqual(parse(request(0)),0)
        self.assertEqual(parse(request(0xFFFFFFFF)),0xFFFFFFFF)
        for invalid in ('r','~VRST:00000007:0000',request()+'h',request().lower()):
            self.assertIsNone(parse(invalid))
        valid=request()
        for index in range(1,len(valid)):
            bad=valid[:index]+('0' if valid[index]!='0' else '1')+valid[index+1:]
            self.assertIsNone(parse(bad))

    def test_single_r_and_bad_crc_never_close_or_restart(self):
        scope,scanner=self.scope();handler=scope['SerialInterruptHandler']()
        for command in ('r','~VRST:00000007:0000',request()+'junk'):
            handler.handle_serial_data(command)
        scope['restart_program'].assert_not_called()
        scope['ser'].close.assert_not_called();scanner.stop.set.assert_not_called()

    def test_valid_command_stops_workers_and_restarts_once(self):
        scope,scanner=self.scope();handler=scope['SerialInterruptHandler']()
        handler.handle_serial_data(request());handler.handle_serial_data(request())
        scanner.stop.set.assert_called_once()
        scanner.capture_thread.join.assert_called_once_with(timeout=2)
        scanner.decode_thread.join.assert_called_once_with(timeout=2)
        scope['ser'].close.assert_called_once();scope['restart_program'].assert_called_once()

    def test_fragmented_restart_waits_for_newline_and_retains_next_command(self):
        scope,_=self.scope();port=scope['ser'];port.in_waiting=1
        wire=request()+'\n'
        port.readline.side_effect=[wire[:10].encode(),(wire[10:]+'j').encode()]
        self.assertIsNone(scope['receive_data']())
        self.assertEqual(scope['receive_data'](),request())
        port.in_waiting=0
        self.assertEqual(scope['receive_data'](),'j')

    def test_bad_line_is_consumed_without_splitting_into_motion_commands(self):
        scope,_=self.scope();port=scope['ser'];port.in_waiting=1
        port.readline.return_value=b'~VRST:bad-rjkl\nh'
        command=scope['receive_data']()
        scope['SerialInterruptHandler']().handle_serial_data(command)
        scope['restart_program'].assert_not_called()
        port.in_waiting=0;self.assertEqual(scope['receive_data'](),'h')

if __name__=='__main__':unittest.main()
