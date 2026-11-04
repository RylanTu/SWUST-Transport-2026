"""测试当前VisionService与串口解析器，不提取已经删除的旧类。"""
from binascii import crc_hqx
import unittest
from unittest.mock import Mock, patch
from SWUST2026 import VisionService, vision_restart_sequence
from vision_protocol import VisionSerial
from test_dynamic_pick_service import Port


def request(sequence=7):
    body='VRST:%08X' % sequence
    return '~%s:%04X' % (body, crc_hqx(body.encode(),0xffff))


class RestartCommandTests(unittest.TestCase):
    def test_exact_crc_and_sequence(self):
        self.assertEqual(vision_restart_sequence(request(0)),0)
        self.assertEqual(vision_restart_sequence(request(0xffffffff)),0xffffffff)
        for invalid in ('r','~VRST:00000007:0000',request()+'h',request().lower()):
            self.assertIsNone(vision_restart_sequence(invalid))
        valid=request()
        for index in range(1,len(valid)):
            self.assertIsNone(vision_restart_sequence(valid[:index]+('0'if valid[index]!='0'else'1')+valid[index+1:]))

    def test_single_r_and_bad_crc_never_close_or_restart(self):
        service=VisionService(Mock(),cameras=Mock(),scanner=Mock())
        with patch('SWUST2026.os.execl') as restart:
            for command in ('r','~VRST:00000007:0000',request()+'junk'):
                service.handle_command(command)
            restart.assert_not_called()
        service.serial.port.close.assert_not_called()
        service.scanner.close.assert_not_called()

    def test_valid_command_closes_workers_and_restarts_once(self):
        service=VisionService(Mock(),cameras=Mock(),scanner=Mock());service.dynamic=Mock()
        with patch('SWUST2026.os.execl') as restart, patch('SWUST2026.time.sleep'):
            service.handle_command(request());service.handle_command(request())
            restart.assert_called_once()
        service.serial.port.close.assert_called_once()
        service.dynamic.close.assert_called_once()
        service.scanner.close.assert_called_once()
        service.cameras.close.assert_called_once()

    def test_fragmented_restart_waits_for_newline_and_retains_next_command(self):
        port=Port();serial=VisionSerial(port);wire=request()+'\n'
        port.data=wire[:10].encode();self.assertIsNone(serial.receive())
        port.data=(wire[10:]+'j').encode();self.assertEqual(serial.receive(),request())
        self.assertEqual(serial.receive(),'j')

    def test_bad_line_never_splits_into_motion_commands(self):
        serial=VisionSerial(Port(b'~VRST:bad-rjkl\nh'))
        self.assertEqual(serial.receive(),'~VRST:bad-rjkl')
        self.assertEqual(serial.receive(),'h')


if __name__=='__main__':unittest.main()
