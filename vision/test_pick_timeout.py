import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from dynamic_pick_service import DynamicPickService
from test_dynamic_pick_service import calibration, Port, decode
from fixed_near_pick_settings import save_pick_timeout, save_skip_black_pick, save_timeout_skip_enabled
from build_raw_pick_runtime import build, enable_trial

class PickTimeoutTests(unittest.TestCase):
    def test_saved_timeout_and_disabled_black_survive_rebuild(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            (folder/'indexed_search.rule-trial.json').write_text(json.dumps({'skip_black_pick':True}))
            (folder/'dynamic_pick_calibration.trial.json').write_text(json.dumps({'indexed_search':{'skip_black_pick':True},'limits':{}}))
            save_pick_timeout(folder,17)
            self.assertEqual(json.loads((folder/"dynamic_pick_calibration.trial.json").read_text())["limits"]["timeout_seconds"],40)
            save_timeout_skip_enabled(folder,True)
            save_skip_black_pick(folder,False)
            rule=json.loads((folder/'indexed_search.rule-trial.json').read_text())
            runtime=json.loads((folder/'dynamic_pick_calibration.trial.json').read_text())
            self.assertEqual(rule,runtime['indexed_search'])
            self.assertEqual(runtime['limits']['timeout_seconds'],17)
            c,r=build();c['indexed_search'].update(rule);c,r=enable_trial(c,r)
            self.assertEqual(c['limits']['timeout_seconds'],17)
            self.assertFalse(c['indexed_search']['skip_black_pick'])
            save_timeout_skip_enabled(folder,False)
            saved=json.loads((folder/'dynamic_pick_calibration.trial.json').read_text())
            self.assertEqual(saved['limits']['timeout_seconds'],40)
            self.assertEqual(saved['indexed_search']['pick_timeout_seconds'],17)
            c,r=build();c['indexed_search'].update(saved['indexed_search']);c,r=enable_trial(c,r)
            self.assertEqual(c['limits']['timeout_seconds'],40)
            self.assertFalse(c['indexed_search']['timeout_skip_enabled'])
            before=(folder/'indexed_search.rule-trial.json').read_bytes()
            for value in (0,-1,301,1.5,float('nan'),float('inf')):
                with self.assertRaises(ValueError):save_pick_timeout(folder,value)
            self.assertEqual(before,(folder/'indexed_search.rule-trial.json').read_bytes())

    def service(self, color=5):
        c=calibration();c['materials']['5']=dict(c['materials']['1'])
        c['limits']['timeout_seconds']=2
        c['indexed_search']=dict(validated=True,direct_grasp=True,overview_enabled=False,
            skip_black_pick=False,timeout_skip_enabled=True,centers_xy_mm=[[150,0],[220,60],[220,-60]])
        s=DynamicPickService(Mock(),Port(),c)
        with patch('dynamic_pick_service.LatestFrame'),patch('dynamic_pick_service.time.monotonic',return_value=10.):
            s.handle('#D,1,1,%d,1000,50,0,180,0,0,7'%color)
        return s

    def test_disabled_skip_opens_camera_and_waits_for_budget_ack(self):
        s=self.service()
        self.assertEqual(decode(s.port.sent[-1])[2],10)
        s.cameras.material.assert_called_once()
        with patch('dynamic_pick_service.time.monotonic',return_value=10.1):
            s.handle('#D,1,2,5,1100,50,0,180,0,0,7')
        self.assertEqual([decode(p)[2] for p in s.port.sent],[10,10])
        s.handle('#T,2,2');self.assertFalse(s.timeout_budget_accepted)
        s.handle('#T,1,40');self.assertFalse(s.timeout_budget_accepted)
        s.handle('#T,1,2');self.assertTrue(s.timeout_budget_accepted)
        s.reader.snapshot.return_value=None
        with patch('dynamic_pick_service.time.monotonic',return_value=10.2):
            s.handle('#D,1,3,5,1200,50,0,180,0,0,7')
        self.assertNotIn(decode(s.port.sent[-1])[2],(9,10,11))

    def test_real_entry_routes_budget_ack_without_cancelling_capture(self):
        from motion_station_entry import make_service
        from vision_protocol import VisionSerial
        service=make_service(Port())
        service.dynamic=Mock(reader=Mock())
        service.publish=Mock()
        serial=VisionSerial(Port(b'#T,1,17\n'))
        with patch.dict('os.environ',{'SWUST_RAW_PICK_TRIAL':'1'}):
            service.handle_command(serial.receive())
        service.dynamic.cancel.assert_not_called()
        service.dynamic.handle.assert_called_once_with('#T,1,17')

    def test_disabled_timeout_keeps_original_abort_instead_of_skip(self):
        s=self.service(1)
        s.settings['indexed_search']['timeout_skip_enabled']=False
        with patch('dynamic_pick_service.time.monotonic',return_value=12.01):
            s.handle('#D,1,2,1,3010,50,0,180,0,0,7')
        self.assertEqual(decode(s.port.sent[-1])[2],3)
        self.assertIsNone(s.session)

    def test_timeout_requests_skip_for_any_color_even_closing(self):
        for color in (1,5):
            for closing in (False,True):
                s=self.service(color);s.handle('#T,1,2');s.closing=closing
                s.reader.snapshot.side_effect=AssertionError('timeout must not run inference')
                with patch('dynamic_pick_service.time.monotonic',return_value=12.01):
                    s.handle('#D,1,2,%d,3010,50,20,180,0,0,7'%color)
                self.assertEqual(decode(s.port.sent[-1])[2],11)
                self.assertEqual(s.session,1)
                s.handle('#X,1,1');self.assertIsNone(s.session)

if __name__=='__main__':unittest.main()
