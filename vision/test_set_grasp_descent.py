"""Check that changing the default descent preserves confirmed manual poses."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from set_grasp_descent import update


class SetGraspDescentTests(unittest.TestCase):
    def test_updates_both_configurations_but_keeps_measured_samples(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            settings = root / 'raw_calibration_settings.json'
            workflow = root / 'calibration_workflow.json'
            settings.write_text(json.dumps({'grab_height_mm': 37, 'ready_push_mm': 40}))
            workflow.write_text(json.dumps({'height_grasp': {
                'grasp_lift_mm': 37,
                'fine_grasp_samples': [{'push_mm': 197, 'yaw_deg': 199.1, 'lift_mm': 36}],
                'material_center_samples': [{'id': 'sample'}],
            }}))
            self.assertEqual(len(update(root, 45)), 2)
            self.assertEqual(json.loads(settings.read_text())['grab_height_mm'], 45)
            grasp = json.loads(workflow.read_text())['height_grasp']
            self.assertEqual(grasp['grasp_lift_mm'], 45)
            self.assertEqual(grasp['fine_grasp_samples'][0]['lift_mm'], 36)
            self.assertEqual(grasp['material_center_samples'][0]['id'], 'sample')
            self.assertEqual(update(root, 45), [])


if __name__ == '__main__':
    unittest.main()
