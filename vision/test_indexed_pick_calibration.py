"""三停位标定闭环的离线测试，所有姿态和相机均为临时合成夹具。"""
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from types import SimpleNamespace
from test_motion_calibration import fixture, hand_samples, evidence, indexed_samples
from indexed_pick_calibration import record
from calibration_trial import run_trial


class IndexedCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.m,k = fixture(self.tmp.name)
        hand_samples(self.m,k); self.m.record_evidence(evidence())

    def test_missing_stops_block_trial_config(self):
        with self.assertRaisesRegex(ValueError,'三个停位'):
            self.m.dynamic_config(trial=True,indexed=True)

    def test_verified_stops_export_and_edit_invalidates(self):
        indexed_samples(self.m)
        c = self.m.dynamic_config(trial=True,indexed=True)
        self.assertEqual(len(c['indexed_search']['centers_xy_mm']),3)
        self.assertFalse(c['capture_validated'])
        pose = dict(push_mm=40,lift_mm=100,yaw_deg=160)
        record(self.m,pose,1,False,True,'remeasured')
        with self.assertRaisesRegex(ValueError,'三个停位'):
            self.m.dynamic_config(trial=True,indexed=True)
        self.assertEqual(self.m.data['evidence']['capture_trials'],[])

    def test_bad_repeat_and_stale_geometry_rejected(self):
        indexed_samples(self.m)
        pose = dict(push_mm=45,lift_mm=100,yaw_deg=160)
        with self.assertRaisesRegex(ValueError,'2mm'):
            record(self.m,pose,1,True,True,'bad repeat')
        self.m.data['settings']['base_radius_mm'] += 1
        with self.assertRaisesRegex(ValueError,'当前配置'):
            record(self.m,pose,1,True,True,'stale')

    def test_duplicate_locations_and_wrong_height_rejected(self):
        indexed_samples(self.m)
        for slot in (2,3):
            pose = dict(push_mm=40,lift_mm=100,yaw_deg=160)
            record(self.m,pose,slot,False,True,'duplicate')
            record(self.m,pose,slot,True,True,'duplicate check')
        with self.assertRaisesRegex(ValueError,'重叠'):
            self.m.dynamic_config(trial=True,indexed=True)
        indexed_samples(self.m)
        pose = dict(push_mm=40,lift_mm=0,yaw_deg=160)
        record(self.m,pose,1,False,True,'wrong height')
        record(self.m,pose,1,True,True,'wrong height check')
        with self.assertRaisesRegex(ValueError,'夹持高度'):
            self.m.dynamic_config(trial=True,indexed=True)

    def test_old_firmware_cannot_start_trial_or_camera(self):
        indexed_samples(self.m)
        config = self.m.dynamic_config(trial=True,indexed=True)
        agent = SimpleNamespace(serial_lock=threading.Lock(),trial_cancel=threading.Event(),
            uncertain=False,pose=Mock(return_value={'ready':True}),
            exchange=Mock(side_effect=['TRIAL V1','LEGACY V4']))
        with patch('calibration_trial.__file__',str(Path(self.tmp.name)/'calibration_trial.py')), \
                patch('calibration_trial.TrialCamera') as camera:
            with self.assertRaisesRegex(ValueError,'三停位V5'):
                run_trial(agent,config,1,True)
            camera.assert_not_called()
        self.assertEqual([c.args[0] for c in agent.exchange.call_args_list],['t','j'])
