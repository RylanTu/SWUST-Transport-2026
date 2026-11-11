"""Check supported web routes, persisted poses and read-only existing mapping."""
import http.client
import json
from pathlib import Path
import tempfile
import threading
import unittest
import sys
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
with patch.dict(sys.modules, {'serial': SimpleNamespace()}):
    import calibration_web as web
from placement_calibration import defaults, header

class PanelTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.panel=web.Panel(Path(self.temp.name)/'settings.json')
        self.server=web.Server(('127.0.0.1',0),web.Handler)
        self.server.panel=self.panel
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join()
        self.temp.cleanup()

    def call(self,path,data=None):
        conn=http.client.HTTPConnection('127.0.0.1',self.server.server_port)
        headers={'X-Calibration-Token':self.panel.token,'Content-Type':'application/json'}
        conn.request('GET' if data is None else 'POST',path,None if data is None else json.dumps(data),headers)
        response=conn.getresponse();status=response.status;body=response.read();conn.close()
        return status,body

    def test_removed_tools_cannot_change_data(self):
        for path in ('/advanced','/fine_calibration_ui.js','/download/raw_height_config.h','/download/navigation.json'):
            self.assertEqual(self.call(path)[0],404)
        for path in ('/api/calibration','/api/navigation','/api/adopt'):
            self.assertEqual(self.call(path,{})[0],404)
        for action in ('fine_move','fine_grasp','nav_x'):
            self.assertEqual(self.call('/api/action',{'action':action,'value':1})[0],409)
        self.assertFalse(self.panel.snapshot()['busy'])

    def test_pages_and_current_measured_defaults(self):
        for path in ('/','/placement','/threshold','/api/state'):
            self.assertEqual(self.call(path)[0],200)
        config = defaults()
        self.assertEqual(config["tray"]["pickup_lift_mm"], 35)
        self.assertEqual(config["tray"]["dropoff_lift_mm"], 30)
        self.assertEqual(config["tray"]["push_mm"], 55.0)
        self.assertEqual(config["tray"]["yaw_actual_deg"], 155.2)
        self.assertEqual(config["rough_flat"][0]["push_mm"], 86.5)
        self.assertEqual(config["rough_flat"][0]["lift_mm"], 128)
        self.assertEqual(config["temp_stack"][0]["lift_mm"], 68)
        self.assertIn("331.3", header(config))

    def test_save_uses_actual_reported_pose_and_roundtrips(self):
        self.panel.state.update(push_mm=83.2,lift_mm=125,yaw_deg=182.4,pose_ready=True,
                                pose_source='主控回报',uncertain=False)
        status,body=self.call('/api/placement',{'group':'rough_flat','slot':2,'confirmed':True})
        self.assertEqual(status,200,body)
        saved=json.loads(body)['rough_flat'][1]
        self.assertEqual(saved['push_mm'],83.2)
        self.assertEqual(saved['yaw_actual_deg'],182.4)
        reload=web.Panel(Path(self.temp.name)/'settings.json')
        self.assertEqual(reload.placement.snapshot()['rough_flat'][1],saved)

    def test_freeze_and_threshold_preview_without_motion(self):
        import time
        self.panel.raw_frame=np.zeros((480,640,3),np.uint8)
        self.panel.jpeg_at=time.monotonic()
        self.assertEqual(self.call('/api/freeze',{})[0],200)
        status,body=self.call('/api/color-preview',{'color':'2','bands':[[[15,20,20],[40,255,255]]]})
        self.assertEqual(status,200,body[:100]);self.assertTrue(body.startswith(b'\xff\xd8'))
        self.assertEqual(self.call('/api/color-threshold',{'operation':'get','color':'2'})[0],200)

if __name__=='__main__': unittest.main()
