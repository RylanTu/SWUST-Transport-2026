import unittest
from threading import Event
import numpy as np
from station_failure_writer import StationFailureWriter
class WriterTest(unittest.TestCase):
 def test_writer_does_not_block_and_preserves_frame(self):
  entered=Event();release=Event();saved=[]
  def save(frame,metadata,folder):
   entered.set();self.assertTrue(release.wait(2));saved.append(int(frame[0,0]));return folder
  writer=StationFailureWriter(save)
  frame=np.ones((2,2),dtype=np.uint8)
  self.assertTrue(writer.submit(frame,{},'test'))
  self.assertTrue(entered.wait(1));frame[:]=9
  self.assertTrue(writer.submit(frame,{},'test'))
  self.assertTrue(writer.submit(frame,{},'test'))
  self.assertFalse(writer.submit(frame,{},'test'))
  release.set();writer.queue.join()
  self.assertEqual(saved,[1,9,9])
if __name__=='__main__':unittest.main()
