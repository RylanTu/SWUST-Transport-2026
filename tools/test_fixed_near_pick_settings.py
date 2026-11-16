import json
import tempfile
import unittest
from pathlib import Path
from fixed_near_pick_settings import save_fixed_near_pick
from build_raw_pick_runtime import build,enable_trial
from indexed_stop_pick import IndexedStopPick
from dynamic_pick_service import Geometry
from dynamic_grasp import Limits


class FixedNearSettingsTests(unittest.TestCase):
    def test_toggle_preserves_normal_stop_preference_and_thresholds(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            rule=dict(require_stopped_grasp=False,stop_seconds=.25)
            (folder/'indexed_search.rule-trial.json').write_text(json.dumps(rule))
            (folder/'dynamic_pick_calibration.trial.json').write_text(json.dumps(dict(indexed_search=rule)))
            for enabled in (True,False):
                save_fixed_near_pick(folder,enabled)
                saved=json.loads((folder/'indexed_search.rule-trial.json').read_text())
                runtime=json.loads((folder/'dynamic_pick_calibration.trial.json').read_text())['indexed_search']
                self.assertEqual(saved,runtime)
                self.assertEqual(saved['fixed_near_pick'],enabled)
                self.assertFalse(saved['require_stopped_grasp'])
                self.assertEqual(saved['stop_seconds'],.25)

    def test_real_runtime_builder_preserves_policy_and_valid_near_pose(self):
        config,report=build()
        config['indexed_search']['fixed_near_pick']=True
        config,report=enable_trial(config,report)
        g=Geometry(config)
        x=IndexedStopPick(config['indexed_search'],g,Limits(**config['limits']),calibration_trial=True)
        self.assertTrue(x.fixed_near_pick)
        self.assertTrue(x.require_stopped_grasp)
        self.assertTrue(g.corridor(x.fixed_near_pose,x.fixed_near_pose))
        self.assertEqual(x.index,0)
        self.assertEqual(x.descent_by_stop['0'],45.)


if __name__=='__main__':unittest.main()
