"""Geometry, invalidation, persistence and HTTP checks without hardware."""
import json
import sys
import tempfile
import threading
import re
from html.parser import HTMLParser
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest import mock
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import cv2
import numpy as np
from calibration_workflow import Workflow
with mock.patch.dict(sys.modules,{'serial':SimpleNamespace()}):
    import calibration_web as web


class WorkflowTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.w=Workflow(Path(self.temp.name)/'calibration.json')

    def tearDown(self): self.temp.cleanup()

    def plane(self):
        for j in range(3):
            for i in range(5): self.w.edit('point',dict(index=j*5+i+1,u=60+i*100,v=400-j*120))
        self.w.edit('fit_plane',{})

    def mechanical(self):
        for p,role in [(40,'train'),(60,'train'),(50,'check')]:
            self.w.edit('mechanical_point',dict(push_mm=p,distance_mm=2*p-10,role=role))
        self.w.edit('fit_mechanical',{})

    def test_coordinates_origin_and_mechanical_prediction(self):
        self.plane();self.mechanical()
        self.w.edit('reference',dict(origin_x_mm=-80,origin_y_mm=50,height_mm=70))
        p=self.w.predict(260,280)
        self.assertAlmostEqual(p['lateral_mm'],0,places=4)
        self.assertAlmostEqual(p['wheel_distance_mm'],90,places=4)
        self.assertAlmostEqual(p['push_mm'],50,places=4)
        self.assertTrue(p['within_mechanical_samples'])
        with self.assertRaises(ValueError): self.w.predict(630,470)
        other=Workflow(self.w.path)
        self.assertEqual(other.snapshot()['mechanical'],self.w.snapshot()['mechanical'])
        self.assertAlmostEqual(other.predict(260,280)['push_mm'],50,places=4)

    def test_independent_errors_and_sample_changes(self):
        self.plane()
        self.w.edit('point',dict(index=11,u=60,v=190))
        self.assertIsNone(self.w.snapshot()['plane'])
        with self.assertRaises(ValueError): self.w.edit('fit_plane',{})
        self.mechanical()
        self.w.edit('mechanical_point',dict(push_mm=55,distance_mm=400,role='check'))
        self.assertIsNone(self.w.snapshot()['mechanical'])
        with self.assertRaises(ValueError): self.w.edit('fit_mechanical',{})
        with self.assertRaises(ValueError): self.w.edit('point',dict(index=True,u=2,v=3))
        with self.assertRaises(ValueError): self.w.edit('reference',dict(origin_x_mm=float('nan'),origin_y_mm=0,height_mm=70))

    def test_lens_calculation_and_coordinate_invalidation(self):
        self.plane()
        with self.assertRaises(ValueError): self.w.edit('undistort',dict(enabled=True))
        obj=np.zeros((54,3),np.float32);obj[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*20
        k=np.array([[540.,0,320],[0,530.,240],[0,0,1]])
        for n in range(18):
            r=np.array([.1+(n%3)*.1,-.2+(n%5)*.08,(n%4)*.07])
            t=np.array([-100.+(n%4)*25,-60.+(n%3)*20,450.+(n%5)*20])
            corners,_=cv2.projectPoints(obj,r,t,k,np.zeros(5))
            self.w.samples.append(corners.astype(np.float32))
        self.w.fit_lens()
        lens=self.w.snapshot()['lens']
        self.assertLess(lens['rms_px'],.01)
        self.assertIsNone(self.w.snapshot()['plane'])
        self.w.edit('undistort',dict(enabled=True))
        self.assertEqual(self.w.correct(np.zeros((480,640,3),np.uint8)).shape,(480,640,3))
        self.w.edit('clear_lens',{})
        self.assertEqual(self.w.snapshot()['lens_samples'],0)
        self.assertFalse(self.w.snapshot()['undistort'])

    def test_corner_capture_duplicate_and_non_board(self):
        board=np.full((480,640,3),255,np.uint8)
        for y in range(7):
            for x in range(10):
                if (x+y)%2==0: board[80+y*40:80+(y+1)*40,100+x*40:100+(x+1)*40]=0
        self.w.lens_sample(board)
        with self.assertRaises(ValueError): self.w.lens_sample(board)
        with self.assertRaises(ValueError): self.w.lens_sample(np.zeros_like(board))

    def test_web_freeze_api_and_motion_interlock(self):
        panel=web.Panel(Path(self.temp.name)/'settings.json')
        panel.raw_frame=np.full((480,640,3),255,np.uint8)
        panel.jpeg_at=__import__('time').monotonic()
        frame_id=panel.calibration(dict(operation='freeze'))['frame_id']
        self.assertTrue(panel.frozen)
        with self.assertRaises(ValueError): panel.calibration(dict(operation='point',index=1,u=20,v=40,frame_id='stale'))
        panel.calibration(dict(operation='point',index=1,u=20,v=40,frame_id=frame_id))
        panel.motion_lock.acquire()
        with self.assertRaises(ValueError): panel.calibration(dict(operation='clear_points'))
        panel.motion_lock.release()
        server=web.Server(('127.0.0.1',0),web.Handler);server.panel=panel
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        base='http://127.0.0.1:%d'%server.server_address[1]
        try:
            with urlopen(base+'/api/state') as response: self.assertEqual(len(json.load(response)['calibration']['points']),1)
            with urlopen(base+'/calibration_ui.js') as response: self.assertIn(b'recordPoint',response.read())
            with urlopen(base+'/snapshot.jpg') as response: self.assertEqual(response.headers['Content-Type'],'image/jpeg')
            with urlopen(base+'/download/calibration-kit.pdf') as response: self.assertTrue(response.read().startswith(b'%PDF'))
            req=Request(base+'/api/calibration',data=b'{"operation":"clear_points"}',headers={'Content-Type':'application/json'})
            with self.assertRaises(HTTPError) as cm: urlopen(req)
            self.assertEqual(cm.exception.code,403)
            req.add_header('X-Calibration-Token',panel.token)
            with urlopen(req) as response: self.assertTrue(json.load(response)['ok'])
            self.assertFalse(panel.workflow.snapshot()['points'])
        finally: server.shutdown();server.server_close();thread.join()

    def test_ui_elements_match_script(self):
        folder=Path(__file__).parent
        ids=[]
        class Parser(HTMLParser):
            def handle_starttag(self,tag,attrs):
                ids.extend(value for key,value in attrs if key=='id')
        Parser().feed((folder/'calibration_web.html').read_text(encoding='utf-8'))
        self.assertEqual(len(ids),len(set(ids)))
        js=(folder/'calibration_ui.js').read_text(encoding='utf-8')
        references=set(re.findall(r"(?:el|calNumber)\('([^']+)'\)",js))
        self.assertFalse(references-set(ids))


if __name__=='__main__': unittest.main()
