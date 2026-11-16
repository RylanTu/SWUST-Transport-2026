import errno
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
from archive_storage import ArchiveSpaceGuard, RESERVE_BYTES


class StorageTests(unittest.TestCase):
    def test_recovers_after_five_seconds_without_restart(self):
        guard=ArchiveSpaceGuard('.')
        with patch('archive_storage.time.monotonic',return_value=10),patch('archive_storage.shutil.disk_usage',return_value=SimpleNamespace(free=1)):
            self.assertFalse(guard.check())
        with patch('archive_storage.time.monotonic',return_value=16),patch('archive_storage.shutil.disk_usage',return_value=SimpleNamespace(free=RESERVE_BYTES+100)):
            self.assertTrue(guard.check(50));self.assertIsNone(guard.reason)

    def test_rolling_prunes_only_numeric_runtime_frames(self):
        from raw_pick_archive import RawPickArchive
        with tempfile.TemporaryDirectory() as folder,patch('raw_pick_archive.threading.Thread'):
            root=Path(folder)
            for name in ('1','2','3','manual-photo'):
                (root/(name+'.jpg')).write_bytes(b'image')
                (root/(name+'.json')).write_text('{}')
            archive=RawPickArchive(root,keep=3,max_bytes=100)
            with patch('raw_pick_archive.shutil.disk_usage',return_value=SimpleNamespace(free=RESERVE_BYTES+1000)):
                archive.prune(10)
            self.assertFalse((root/'1.jpg').exists())
            self.assertFalse((root/'1.json').exists())
            self.assertTrue((root/'manual-photo.jpg').exists())
            self.assertTrue((root/'3.jpg').exists())

    def test_rolling_byte_limit_and_key_event_sampling(self):
        from raw_pick_archive import RawPickArchive
        with tempfile.TemporaryDirectory() as folder,patch('raw_pick_archive.threading.Thread'):
            root=Path(folder)
            for name in ('1','2','3'):(root/(name+'.jpg')).write_bytes(b'x'*20)
            archive=RawPickArchive(root,keep=240,max_bytes=50)
            with patch('raw_pick_archive.shutil.disk_usage',return_value=SimpleNamespace(free=RESERVE_BYTES+1000)):
                archive.prune(10)
            self.assertEqual(len(list(root.glob('*.jpg'))),2)
            with patch('raw_pick_archive.time.monotonic',return_value=1):
                archive.submit(None,dict(action=1))
                archive.submit(None,dict(action=1))
                archive.submit(None,dict(action=2))
            self.assertEqual(archive.pending.qsize(),2)
            self.assertEqual(archive.dropped,1)
    def test_reserve_includes_next_write_and_latches(self):
        guard=ArchiveSpaceGuard('.')
        with patch('archive_storage.shutil.disk_usage',return_value=SimpleNamespace(free=RESERVE_BYTES+50)) as usage:
            self.assertTrue(guard.check(50))
            self.assertFalse(guard.check(51))
            self.assertFalse(guard.check(1))
            self.assertEqual(usage.call_count,2)

    def test_disk_full_pauses_existing_archive_without_delete(self):
        with tempfile.TemporaryDirectory() as folder:
            saved=Path(folder)/'sample.jpg';saved.write_bytes(b'keep')
            guard=ArchiveSpaceGuard(folder);guard.on_error(OSError(errno.ENOSPC,'full'))
            self.assertFalse(guard.check())
            self.assertEqual(saved.read_bytes(),b'keep')
            with self.assertRaises(OSError):guard.require()

    def test_raw_low_space_writes_nothing(self):
        from raw_pick_archive import RawPickArchive
        with tempfile.TemporaryDirectory() as folder,patch('raw_pick_archive.threading.Thread'):
            archive=RawPickArchive(Path(folder)/'frames')
            with patch('archive_storage.shutil.disk_usage',return_value=SimpleNamespace(free=1)):
                archive._write(np.zeros((10,10,3),np.uint8),{})
            self.assertFalse(archive.root.exists())
            self.assertIsNotNone(archive.space.reason)

    def test_pc_low_space_preserves_worker(self):
        from pc_pick_archive import PcPickArchive
        with tempfile.TemporaryDirectory() as folder,patch('pc_pick_archive.threading.Thread'):
            archive=PcPickArchive(folder)
            archive.submit(b'jpeg',{})
            real_get=archive.pending.get
            calls=[0]
            def get():
                calls[0]+=1
                if calls[0]>1:raise KeyboardInterrupt
                return real_get()
            with patch.object(archive.pending,'get',side_effect=get),patch('archive_storage.shutil.disk_usage',return_value=SimpleNamespace(free=1)):
                with self.assertRaises(KeyboardInterrupt):archive._run()
            self.assertEqual(archive.pending.unfinished_tasks,0)
            self.assertFalse(archive.root.exists())

    def test_status_write_failure_does_not_escape_control_loop(self):
        from motion_station_entry import make_service
        with patch('station_remote.enabled',return_value=False):service=make_service(Mock(in_waiting=0))
        service.scanner.snapshot=Mock(return_value=(None,None))
        service.scanner.running=Mock(return_value=False)
        with patch.object(Path,'write_text',side_effect=OSError(errno.ENOSPC,'full')):
            service.publish()
        self.assertIsNotNone(service.last_status_error)


if __name__=='__main__':unittest.main()
