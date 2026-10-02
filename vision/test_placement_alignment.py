"""Test fresh-camera station replies without moving a robot."""
import time
import unittest
from unittest.mock import patch
from threading import Event
import numpy as np
import placement_alignment as align


class Port:
    def __init__(self):self.sent=[]
    def write(self,data):self.sent.append(data)
    def flush(self):pass


class AlignmentTests(unittest.TestCase):
    def test_coarse_uses_two_fresh_frames_and_angle_packet(self):
        p=Port();calls=[]
        def frames(previous):
            seq=previous+1
            return np.zeros((2464,3264,3),np.uint8),seq,(0 if seq==0 else time.monotonic()+1)
        def detect(frame,**kw):
            self.assertEqual(frame.shape,(480,640,3))
            calls.append(kw)
            return dict(u=340,v=140,line_angle_deg=-2)
        with patch.object(align,'find_station_center',side_effect=detect):
            result=align.respond_station(p,'7',frames,None,(340,140),Event())
        self.assertEqual(len(calls),2)  # The stale frame was discarded.
        self.assertFalse(result['fine'])
        self.assertEqual(p.sent,[align.make_frame('P','031602382A-0020')])

    def test_fine_uses_native_crop_and_legacy_packet(self):
        p=Port();native=np.zeros((2464,3264,3),np.uint8)
        def frames(previous):return native,previous+1,time.monotonic()+1
        with patch.object(align,'find_station_center',return_value=dict(u=955,v=519)) as detect:
            result=align.respond_station(p,'0',frames,None,(340,140),Event())
        self.assertEqual(detect.call_args[0][0].shape,(1080,1920,3))
        self.assertTrue(result['fine'])
        self.assertEqual(p.sent,[align.make_frame('P','095505192')])

    def test_cancel_reports_failure_instead_of_fake_alignment(self):
        p=Port();cancel=Event();cancel.set()
        result=align.respond_station(p,'9',lambda _:None,None,(340,140),cancel)
        self.assertIsNone(result)
        self.assertEqual(p.sent,[align.make_frame('P','000000004')])


if __name__=='__main__':unittest.main()
