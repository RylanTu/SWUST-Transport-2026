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
    def test_three_blank_frames_request_bounded_retreat(self):
        p=Port()
        def frames(previous):return np.zeros((480,640,3),np.uint8),previous+1,time.monotonic()+1
        def detect(frame,**kw):kw['diagnostics']['ground_rings']=0
        with patch.object(align,'find_station_center',side_effect=detect) as detector:
            self.assertIsNone(align.respond_station(p,'7',frames,None,(340,140),Event()))
        self.assertEqual(detector.call_count,3)
        self.assertEqual(p.sent,[align.make_frame('P','000000004N')])

    def test_one_ring_resets_blank_streak(self):
        p=Port();counts=iter([0,0,1,0,0,0])
        def frames(previous):return np.zeros((480,640,3),np.uint8),previous+1,time.monotonic()+1
        def detect(frame,**kw):kw['diagnostics']['ground_rings']=next(counts)
        with patch.object(align,'find_station_center',side_effect=detect) as detector:
            align.respond_station(p,'9',frames,None,(340,140),Event())
        self.assertEqual(detector.call_count,6)
        self.assertEqual(p.sent,[align.make_frame('P','000000004N')])

    def test_fine_blank_frames_do_not_request_retreat(self):
        p=Port();cancel=Event();count=0
        def frames(previous):return np.zeros((2464,3264,3),np.uint8),previous+1,time.monotonic()+1
        def detect(full,frame,*args,**kw):
            nonlocal count
            count+=1;kw['diagnostics']['ground_rings']=0
            if count==3:cancel.set()
        with patch.object(align,'station_joint_center',side_effect=detect):
            align.respond_station(p,'0',frames,None,(340,140),cancel)
        self.assertEqual(p.sent,[align.make_frame('P','000000004')])

    def test_coarse_uses_two_fresh_frames_and_angle_packet(self):
        p=Port();calls=[]
        def frames(previous):
            seq=previous+1
            return np.zeros((2464,3264,3),np.uint8),seq,(0 if seq==0 else time.monotonic()+1)
        def detect(frame,**kw):
            self.assertEqual(frame.shape,(2464,3264,3))
            calls.append(kw)
            return dict(u=340,v=140,line_angle_deg=-2)
        with patch.object(align,'find_station_center',side_effect=detect):
            result=align.respond_station(p,'7',frames,None,(340,140),Event())
        self.assertEqual(len(calls),2)  # The stale frame was discarded.
        self.assertFalse(result['fine'])
        self.assertEqual(p.sent,[align.make_frame('P','031602382A-0020')])

    def test_stable_xy_waits_for_visual_angle_stability(self):
        p=Port()
        def frames(previous):
            return np.zeros((480,640,3),np.uint8),previous+1,time.monotonic()+1
        rows=[dict(u=340,v=140,line_angle_deg=angle) for angle in (-3,3,3.4)]
        with patch.object(align,'find_station_center',side_effect=rows) as detect:
            result=align.respond_station(p,'7',frames,None,(340,140),Event())
        self.assertEqual(detect.call_count,3)
        self.assertAlmostEqual(result['line_angle_deg'],3.2)
        self.assertEqual(p.sent,[align.make_frame('P','031602382A+0032')])
        self.assertEqual((result['u'],result['v']),(340,140))
        self.assertEqual(len(p.sent),1)

    def test_missing_or_nonfinite_angle_cannot_confirm_parallel(self):
        p=Port()
        def frames(previous):return np.zeros((480,640,3),np.uint8),previous+1,time.monotonic()+1
        rows=[dict(u=340,v=140),dict(u=340,v=140,line_angle_deg=float('nan')),
              dict(u=340,v=140,line_angle_deg=.2),dict(u=340,v=140,line_angle_deg=.4)]
        with patch.object(align,'find_station_center',side_effect=rows) as detect:
            result=align.respond_station(p,'7',frames,None,(340,140),Event())
        self.assertEqual(detect.call_count,4)
        self.assertAlmostEqual(result['line_angle_deg'],.3)
        self.assertEqual(p.sent,[align.make_frame('P','031602382A+0003')])

    def test_search_preserves_axis_and_requires_two_same_axis_frames(self):
        p=Port()
        def frames(previous):return np.zeros((480,640,3),np.uint8),previous+1,time.monotonic()+1
        rows=[dict(kind='search',search_axis=axis,u=320,v=20,line_angle_deg=0,search_mm=distance)
              for axis,distance in [('x',94.4),('y',-139),('y',-141)]]
        with patch.object(align,'find_station_center',side_effect=rows) as detector:
            result=align.respond_station(p,'7',frames,None,(340,140),Event())
        self.assertEqual(detector.call_count,3)
        self.assertEqual(result['kind'],'search')
        self.assertEqual(result['search_axis'],'y')
        self.assertEqual(p.sent,[align.make_frame('P','000000003V-1400')])

    def test_fine_uses_same_capture_centre_and_angle(self):
        p=Port();native=np.zeros((2464,3264,3),np.uint8)
        def frames(previous):return native,previous+1,time.monotonic()+1
        with patch.object(align,'station_joint_center',return_value=dict(u=955,v=519,line_angle_deg=.7)) as detect:
            result=align.respond_station(p,'0',frames,None,(340,140),Event())
        self.assertEqual(detect.call_args[0][1].shape,(1080,1920,3))
        self.assertTrue(result['fine'])
        self.assertEqual(p.sent,[align.make_frame('P','095505192A+0007')])

    def test_cancel_reports_failure_instead_of_fake_alignment(self):
        p=Port();cancel=Event();cancel.set()
        result=align.respond_station(p,'9',lambda _:None,None,(340,140),cancel)
        self.assertIsNone(result)
        self.assertEqual(p.sent,[align.make_frame('P','000000004')])


if __name__=='__main__':unittest.main()
