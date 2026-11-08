import json
import tempfile
import unittest
from pathlib import Path
import numpy as np
from held_station_profile import load_held_station, held_metric_packet

class ManualMotionTests(unittest.TestCase):
    def test_manual_requires_explicit_scope_and_false_validation(self):
        source=Path(__file__).resolve().parents[1]/"output/two-camera-calibration-20261029/held_station_manual_motion.json"
        data=json.loads(source.read_text(encoding="utf8"))
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/"held.json"
            def save(): p.write_text(json.dumps(data),encoding="utf8")
            save()
            with self.assertRaises(ValueError): load_held_station(155.2,p)
            load_held_station(155.2,p,allow_manual=True)
            with self.assertRaises(ValueError): load_held_station(160,p,allow_manual=True)
            data['scope']='formal';save()
            with self.assertRaises(ValueError): load_held_station(155.2,p,allow_manual=True)

    def test_trial_service_blocks_scan_grasp_and_unloaded_position(self):
        from unittest.mock import Mock, patch
        from motion_station_entry import make_service
        service=make_service(Mock(in_waiting=0))
        service.serial.send=Mock()
        with patch('SWUST2026.VisionService.handle_command') as parent:
            for command in ('#D,start','7','#H,00000001,155.2'):
                service.handle_command(command)
            parent.assert_not_called()
            service.handle_command('#H,00000001,155.2,M')
            parent.assert_called_once_with('#H,00000001,155.2,M')
            service.held_station={'loaded':True}
            service.handle_command('7')
            self.assertEqual(parent.call_count,2)
            for command in ('h','q','1'):service.handle_command(command)
            self.assertEqual(parent.call_count,5)

    def test_diagnostics_do_not_reply_or_replace_request(self):
        from unittest.mock import Mock
        from motion_station_entry import make_service
        service=make_service(Mock(in_waiting=0))
        service.serial.send=Mock();service.publish=Mock()
        service.last_ui_command='1'
        service.handle_command('~FAULT:STATION VIS ERR')
        service.serial.send.assert_not_called()
        self.assertEqual(service.last_ui_command,'1')

    def test_fragmented_long_diagnostic_preserves_handshake(self):
        from unittest.mock import Mock
        from vision_protocol import VisionSerial
        port=Mock(in_waiting=0);serial=VisionSerial(port)
        line='~RAWPATH:'+('1234567890'*15)
        serial.pending=line[:80]
        self.assertIsNone(serial.receive())
        serial.pending+=line[80:]+'\n#H,00000001,155.20,M\n7'
        self.assertEqual(serial.receive(),line)
        self.assertEqual(serial.receive(),'#H,00000001,155.20,M')
        self.assertEqual(serial.receive(),'7')

    def test_oversize_line_discards_tail_not_next_command(self):
        from unittest.mock import Mock
        from vision_protocol import VisionSerial
        serial=VisionSerial(Mock(in_waiting=0))
        serial.pending='~'+('x'*4096)
        self.assertIsNone(serial.receive())
        serial.pending='123q7\nh'
        self.assertEqual(serial.receive(),'h')

    def test_matrix_packet_has_correct_sign_and_cross_terms(self):
        data=json.loads((Path(__file__).resolve().parents[1]/"output/two-camera-calibration-20261029/held_station_manual_motion.json").read_text(encoding="utf8"))
        matrix=np.array(data['camera']['body_mm_from_working_pixel'])
        for offset in ([60,0],[-60,0],[0,-40],[0,30],[20,20],[0,0]):
            center=np.array(data['target'])-np.linalg.solve(matrix,offset)
            packet=held_metric_packet(center,data['target'],data['camera'],False)
            decoded=(np.array([int(packet[:4]),int(packet[4:8])])-[316,238])*1.1805555
            np.testing.assert_allclose(decoded,-np.array(offset),atol=.591)
            self.assertEqual(packet[8:], '2A+0000')

if __name__=='__main__': unittest.main()
