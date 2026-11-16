import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import numpy as np
from manual_photo import ManualPhoto


class PhotoTests(unittest.TestCase):
    def test_reuses_active_reader_and_saves_independently(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);token='a'*32
            (root/'manual-photo-request.json').write_text(json.dumps(dict(id=token)))
            reader=Mock();reader.snapshot.return_value=(time.monotonic(),np.zeros((20,20,3),np.uint8))
            cameras=Mock(material_exposure_us=1500)
            service=SimpleNamespace(dynamic=SimpleNamespace(reader=reader,indexed_pose=None),cameras=cameras)
            photo=ManualPhoto(root);photo.poll(service);photo.worker.join(3)
            metadata=json.loads((root/'manual-photos'/(token+'.json')).read_text(encoding='utf8'))
            self.assertTrue(metadata['ok']);self.assertIn('warning',metadata)
            self.assertTrue((root/'manual-photos'/(token+'.jpg')).exists())
            cameras.prepare_material.assert_not_called()

    def test_busy_station_does_not_open_camera(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);token='b'*32
            (root/'manual-photo-request.json').write_text(json.dumps(dict(id=token)))
            service=SimpleNamespace(dynamic=None,cameras=Mock(),visual_phase='station_processing')
            ManualPhoto(root).poll(service)
            self.assertFalse(json.loads((root/'manual-photos'/(token+'.json')).read_text(encoding='utf8'))['ok'])
            service.cameras.prepare_material.assert_not_called()

    def test_expired_frame_waits_without_saving_stale_photo(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);token='c'*32
            (root/'manual-photo-request.json').write_text(json.dumps(dict(id=token)))
            reader=Mock();reader.snapshot.return_value=(time.monotonic()-10,np.zeros((2,2,3),np.uint8))
            service=SimpleNamespace(dynamic=SimpleNamespace(reader=reader),cameras=Mock())
            photo=ManualPhoto(root);photo.poll(service)
            self.assertIsNotNone(photo.pending)
            self.assertFalse((root/'manual-photos').exists())


if __name__=='__main__':unittest.main()
