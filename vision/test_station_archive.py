import unittest,tempfile,threading,json
from pathlib import Path
from unittest.mock import patch
from station_archive import StationArchive
class ArchiveTests(unittest.TestCase):
 def test_queue_full_never_waits_for_disk(self):
  entered=threading.Event();release=threading.Event()
  def slow(*args):entered.set();release.wait(3)
  with tempfile.TemporaryDirectory() as folder,patch.object(StationArchive,'_write',side_effect=slow):
   w=StationArchive(folder,capacity=1)
   try:
    self.assertTrue(w.submit('a',[b'x']*5,{}));self.assertTrue(entered.wait(1))
    self.assertTrue(w.submit('b',[b'x']*5,{}));self.assertFalse(w.submit('c',[b'x']*5,{}));self.assertEqual(w.dropped,1)
   finally:release.set();w.close()
 def test_complete_record_and_retention(self):
  with tempfile.TemporaryDirectory() as folder:
   w=StationArchive(folder,keep=1)
   w.submit('001',[b'x']*5,{'ok':True});w.submit('002',[b'y']*5,{'ok':False});w.close()
   p=Path(folder);self.assertFalse((p/'001').exists());self.assertEqual(json.loads((p/'002/result.json').read_text())['ok'],False)
   self.assertEqual(len(list((p/'002').glob('*.jpg'))),5)
 def test_disk_error_does_not_kill_worker(self):
  with tempfile.TemporaryDirectory() as folder,patch.object(StationArchive,'_write',side_effect=[OSError('disk full'),None]) as write:
   w=StationArchive(folder);w.submit('a',[],{});w.submit('b',[],{});w.close()
   self.assertEqual(w.errors,1);self.assertEqual(write.call_count,2)
if __name__=='__main__':unittest.main()
