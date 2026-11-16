"""部署版本与受控重启回归：不连接设备，不启动或结束实际进程。"""
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'vision'))
from release_identity import source_manifest, source_digest
import start_raw_pick_worker as raw
import start_station_batch_worker as station


class IdentityTests(unittest.TestCase):
    def test_all_sources_and_membership_change_digest(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            p=root/'material_circle_fast.py';p.write_text('old')
            first=source_digest(root)
            p.write_text('new');self.assertNotEqual(first,source_digest(root))
            second=source_digest(root)
            (root/'pick_cadence.py').write_text('new module')
            self.assertNotEqual(second,source_digest(root))
            (root/'pick_cadence.py').unlink()
            self.assertEqual(second,source_digest(root))
            self.assertEqual(set(source_manifest(root)),{'material_circle_fast.py'})

    def test_health_keeps_startup_fingerprint(self):
        import station_precision_worker as worker
        with patch.object(worker,'source_digest',return_value='new-disk-code'):
            self.assertEqual(worker.health_status(None,None)['source_sha256'],worker.LOADED_SOURCE_SHA256)

    def run_start(self, module, old_source, unknown=False):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'vision').mkdir();(root/'vision/x.py').write_text('new')
            (root/'tmp').mkdir();(root/'tmp/station-motion-token.txt').write_text('test')
            config=root/'output/two-camera-calibration-20261029';config.mkdir(parents=True)
            (config/'dynamic_pick_calibration.trial.json').write_text('{}')
            current=source_digest(root/'vision')
            state=dict(serial_owner=False,source_sha256=current,capabilities=['dynamic-v2'],
                       dynamic_calibration_sha256='config',calibration_sha256='config',version='held-station-batch-v1')
            old=dict(state,source_sha256=old_source if old_source!='current' else current)
            if unknown:old['serial_owner']=True
            replies=[old] if old_source=='current' or unknown else [old,OSError('stopped'),state]
            def response(*args,**kwargs):
                item=replies.pop(0)
                if isinstance(item,Exception):raise item
                return io.StringIO(json.dumps(item))
            with patch.object(module,'ROOT',root),patch.object(module,'urlopen',side_effect=response), \
                 patch.object(module,'stop_owned_worker') as stop, \
                 patch.object(module.subprocess,'Popen',return_value=Mock(pid=123,poll=Mock(return_value=None))) as launch, \
                 patch('dynamic_pick_service.DynamicPickService'),patch('dynamic_inference.calibration_digest',return_value='config'), \
                 patch.object(station,'load_held_station',return_value=dict(camera={},target={})), \
                 patch.object(station,'profile_digest',return_value='config'):
                fn=module.start if module is raw else module.main
                if unknown:
                    with self.assertRaises(RuntimeError):fn()
                    stop.assert_not_called();launch.assert_not_called()
                else:
                    fn()
                    self.assertEqual(stop.call_count,old_source!='current')
                    self.assertEqual(launch.call_count,old_source!='current')

    def test_code_only_change_restarts_both_workers(self):
        for module in (raw,station):
            with self.subTest(module=module.__name__):self.run_start(module,'old')

    def test_legacy_missing_fingerprint_restarts(self):
        for module in (raw,station):self.run_start(module,None)

    def test_current_process_reused(self):
        for module in (raw,station):self.run_start(module,'current')

    def test_unknown_process_not_terminated(self):
        for module in (raw,station):self.run_start(module,'old',unknown=True)


if __name__=='__main__':unittest.main()
