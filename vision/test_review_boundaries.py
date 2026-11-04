"""审查缺陷回归：不打开相机/串口，使用可控时钟与丢帧/丢包注入。"""
import csv
import importlib.util
import struct
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from arm_pose_history import ArmPoseHistory
from dynamic_pick_service import DynamicPickService
from test_dynamic_pick_service import calibration, Port, decode

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('raw_record', ROOT/'tools/record_flow_raw.py')
raw_record = importlib.util.module_from_spec(spec)
spec.loader.exec_module(raw_record)


class ReviewBoundaries(unittest.TestCase):
    def test_health_reports_loaded_dynamic_capability_and_digest(self):
        from station_precision_worker import health_status
        from dynamic_inference import calibration_digest
        static=health_status(SimpleNamespace(digest='static'),None)
        self.assertNotIn('dynamic-v2',static['capabilities'])
        self.assertIsNone(static['dynamic_calibration_sha256'])
        config=calibration()
        status=health_status(None,SimpleNamespace(settings=config))
        self.assertEqual(status['capabilities'],['dynamic-v2'])
        self.assertEqual(status['dynamic_calibration_sha256'],calibration_digest(config))

    def test_pose_uses_independent_axis_timestamps(self):
        history = ArmPoseHistory(.12)
        # 两轴回包错开，位置对应100mm/s、200mm/s。错用同一个接收时刻会有毫米级误差。
        for t in (1., 1.04, 1.08):
            history.append_axis('push_mm', t-.02, (t-.02)*100)
            history.append_axis('lift_mm', t-.005, (t-.005)*200)
            history.append_axis('yaw_deg', t, 180)
        result = history.at(1.03)
        self.assertAlmostEqual(result['push_mm'], 103.)
        self.assertAlmostEqual(result['lift_mm'], 206.)
        # 重发旧反馈不能延长插值范围。
        self.assertFalse(history.append_axis('push_mm', 1.06, 999))
        with self.assertRaises(ValueError): history.at(1.07)

    def test_target_reappears_after_prediction_window(self):
        class Frames:
            def __init__(self, *args): pass
            def snapshot(self, before): return time.monotonic()-.04, np.zeros((480,640,3), np.uint8)
            def close(self): pass
        service = DynamicPickService(Mock(), Port(), calibration())
        observed = []
        def detect(*args):
            now = time.monotonic()
            observed.append(now)
            return [] if 1.2 <= now < 1.8 else [np.array([160.,0.])]
        with patch('dynamic_pick_service.LatestFrame', Frames), patch('dynamic_inference.InferenceBackend.detect', side_effect=detect):
            for index in range(30):
                now = 1+index*.04
                with patch('dynamic_pick_service.time.monotonic', return_value=now):
                    service.handle('#D,9,%d,1,%d,40,0,180,0,0,2' % (index+1,1000+index*40))
                self.assertNotEqual(decode(service.port.sent[-1])[2], 3)
        self.assertTrue(any(t > 1.8 for t in observed))
        self.assertGreaterEqual(service.tracker.count, 3)

    def make_closing(self):
        s = DynamicPickService(None, Port(), calibration()); s.load()
        s.session=7; s.last_sequence=22; s.closing=True; s.close_sequence=20
        s.close_sent_at=1.; s.close_packet=b'unchanged command'; s.close_retried=False; s.close_accepted=False
        return s

    def test_close_retry_is_bounded_and_keeps_original_id(self):
        s=self.make_closing()
        s.check_close_receipt(1.04); self.assertFalse(s.port.sent)
        s.check_close_receipt(1.08); self.assertEqual(s.port.sent,[s.close_packet])
        s.check_close_receipt(1.1); self.assertEqual(len(s.port.sent),1)
        with self.assertRaises(ValueError): s.check_close_receipt(1.13)

    def test_close_ack_must_match_session_and_id(self):
        s=self.make_closing()
        s.handle('#A,8,20,ACCEPTED'); self.assertFalse(s.close_accepted)
        s.handle('#A,7,19,ACCEPTED'); self.assertFalse(s.close_accepted)
        s.handle('#A,7,20,ACCEPTED'); self.assertTrue(s.close_accepted)
        s.check_close_receipt(1.3); self.assertFalse(s.port.sent)

    def test_idle_service_polls_dynamic_cleanup(self):
        from SWUST2026 import VisionService
        service=VisionService(Mock(), cameras=Mock(), scanner=Mock())
        service.dynamic=Mock(); service.serial=Mock()
        calls=[]
        def receive():
            calls.append(1)
            if len(calls)==4: service.running=False
            return None
        service.serial.receive.side_effect=receive
        with patch('SWUST2026.os.name','nt'),patch('SWUST2026.time.sleep'):
            service.run()
        self.assertEqual(service.dynamic.poll.call_count,4)

    def test_close_completion_wait_does_not_use_idle_timeout(self):
        s=self.make_closing(); s.reader=Mock(); s.last_command=1.
        with patch('dynamic_pick_service.time.monotonic',return_value=1.6): s.poll()
        self.assertIsNotNone(s.reader)
        with patch('dynamic_pick_service.time.monotonic',return_value=2.): s.poll()
        self.assertIsNone(s.reader)

    def test_raw_restart_wrap_duplicate_and_reordering(self):
        epoch=raw_record.StreamEpoch()
        epoch.observe(1000,10000)
        self.assertEqual(epoch.observe(0,0)[0],'restart_candidate')
        self.assertEqual((epoch.lost,epoch.epoch),(0,1))
        epoch.observe(1,1)
        self.assertEqual(epoch.observe(1,1)[0],'duplicate')
        epoch.observe(100,100)
        self.assertEqual(epoch.observe(99,99)[0],'out_of_order')
        before=epoch.lost; epoch.observe(101,101); self.assertEqual(before,epoch.lost)
        epoch=raw_record.StreamEpoch();epoch.observe(0xffffffff,0xfffffffe)
        self.assertEqual(epoch.observe(0,1),('data',0,True));self.assertEqual(epoch.epoch,0)

    def test_raw_reboot_is_separate_csv_epoch_zero_quality_preserved(self):
        sensor=b'\xfe\x0a'+struct.pack('<hhHHBB',-69,21,2500,0,0,0)
        checksum=0
        for b in sensor[2:12]: checksum^=b
        sensor+=bytes([checksum,0x55])
        def envelope(seq,ms,b):
            frame=b'\xa5\x5a'+struct.pack('<IIBB',seq,ms,0,b);check=0
            for v in frame:check^=v
            return frame+bytes([check])
        chunks=[b''.join(envelope(1000+i,10000+i,b)for i,b in enumerate(sensor)),
                b''.join(envelope(i,i,b)for i,b in enumerate(sensor))]
        class FakePort:
            def __init__(self,**kwargs):self.index=0
            def open(self):pass
            def __enter__(self):return self
            def __exit__(self,*args):pass
            def read(self,n):
                if self.index==len(chunks):raise KeyboardInterrupt
                result=chunks[self.index];self.index+=1;return result
        with tempfile.TemporaryDirectory() as folder, patch.dict(sys.modules,{'serial':SimpleNamespace(Serial=FakePort)}),patch.object(sys,'argv',['record_flow_raw','--output',folder]):
            raw_record.main();dest=next(Path(folder).iterdir())
            with (dest/'frames.csv').open(newline='') as f:frames=list(csv.DictReader(f))
            with (dest/'bytes.csv').open(newline='') as f:received=list(csv.DictReader(f))
            self.assertEqual([r['epoch']for r in frames],['0','1'])
            self.assertTrue(all(r['raw_x']=='-69' and r['quality']=='0'for r in frames))
            self.assertEqual(received[-1]['lost_bytes_total'],'0')
            self.assertEqual((dest/'transport.bin').read_bytes(),b''.join(chunks))


if __name__=='__main__':unittest.main()
