import unittest
from start_raw_pick_worker import owned_worker,ROOT
class OwnedWorkerTests(unittest.TestCase):
    def test_identity(self):
        row=dict(ProcessId=123,ExecutablePath='C:/python/python.exe',CommandLine=f'python "{ROOT}/vision/station_precision_worker.py" --port 18983 --dynamic-calibration "{ROOT}/output/two-camera-calibration-20261029/dynamic_pick_calibration.trial.json" --raw-pick-trial')
        self.assertTrue(owned_worker(row,123))
        self.assertFalse(owned_worker(row,124))
        for old,new in [('18983','18982'),('station_precision_worker.py','other.py'),('dynamic_pick_calibration.trial.json','other.json'),('--raw-pick-trial','')]:
            self.assertFalse(owned_worker(dict(row,CommandLine=row['CommandLine'].replace(old,new)),123))
