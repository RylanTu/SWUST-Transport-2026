import json
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np
from station_trace import StationTrace, StationTraceWriter


class StationTraceTests(unittest.TestCase):
    def test_success_failure_images_metadata_and_retention(self):
        with tempfile.TemporaryDirectory() as folder:
            writer = StationTraceWriter(folder, keep=2)
            for status in ('accepted', 'unavailable', 'accepted'):
                trace = StationTrace(writer, 'fine', (340, 140))
                raw = np.full((48, 64, 3), 80, np.uint8)
                trace.observe(raw, raw, raw[:24, :32],
                              dict(u=np.float32(955), v=519, line_angle_deg=.6),
                              dict(ground_rings=3))
                raw[:] = 140
                trace.observe(raw, raw, raw[:24, :32], None, dict(ground_rings=2))
                trace.finish(status, '095505192A+0006' if status == 'accepted' else None)
                writer.queue.join()
            records = list(Path(folder).glob('stack-*.json'))
            self.assertEqual(len(records), 2)
            self.assertEqual(len(list(Path(folder).glob('*.jpg'))), 8)
            for record in records:
                data = json.loads(record.read_text())
                self.assertEqual(len(data['frames']), 2)
                self.assertEqual(data['frames'][0]['result']['u'], 955)
                self.assertIsNone(data['frames'][1]['result'])
                first = cv2.imread(str(Path(folder) / data['images']['first-raw']))
                last = cv2.imread(str(Path(folder) / data['images']['last-raw']))
                self.assertEqual(int(first[0, 0, 0]), 80)
                self.assertEqual(int(last[0, 0, 0]), 140)


if __name__ == '__main__':
    unittest.main()
