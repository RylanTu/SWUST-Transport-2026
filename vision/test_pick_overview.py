"""中心总览离线回归：不连接设备，不开启真实抓取。"""
import unittest
from unittest.mock import patch
import numpy as np
import cv2
from test_indexed_stop_pick import controller
from dynamic_pick_service import detect,detect_all

class OverviewTests(unittest.TestCase):
    def test_center_first_and_only_target_slot(self):
        x=controller(True);q=np.array([40.,0.,180.])
        for n in range(40):
            a,q=x.step(q,n*.04,[[220,60]],n*.04,{'grasp_z_mm':100},color_points={'1':[[220,60]],'2':[[150,0]]})
            self.assertEqual(a,1)
            self.assertEqual(q[1],0)
            if not x.overview_pending:break
        self.assertEqual(x.index,1)
        self.assertEqual(x.overview_reason,'target_found')
        self.assertIsNone(x.anchor)
        self.assertEqual(set(x.overview_colors),{'1','2'})

    def test_empty_or_partial_overview_falls_back(self):
        x=controller(True);q=x.overview_pose.copy()
        for n in range(10): x.step(q,n*.04,[],n*.04,{'grasp_z_mm':100})
        self.assertFalse(x.overview_pending)
        self.assertEqual(x.overview_reason,'partial_or_empty_fov')

    def test_duplicate_does_not_expire_overview(self):
        x=controller(True);q=x.overview_pose.copy()
        x.step(q,1,[],1,{'grasp_z_mm':100})
        for _ in range(10):self.assertIsNone(x.step(q,1,[],1.1,{'grasp_z_mm':100}))
        self.assertTrue(x.overview_pending)

    def test_raise_before_horizontal_move(self):
        x=controller(True);q=np.array([40.,20.,180.])
        a,r=x.step(q,1,[],1,{'grasp_z_mm':100})
        self.assertEqual(a,1)
        np.testing.assert_equal(q[[0,2]],r[[0,2]])
        self.assertLess(r[1],q[1])

    def test_shared_undistortion_same_detection(self):
        x=controller(True);g=x.g;q=x.overview_pose
        image=np.full((480,640,3),180,np.uint8)
        materials={str(i):dict(top_z_mm=100,top_radius_mm=20,grasp_z_mm=100) for i in (1,2,6)}
        for c,p,bgr in [('1',[150,0],(0,0,255)),('2',[220,60],(255,0,0)),('6',[220,-60],(0,255,255))]:
            uv=g.project([*p,100],q)
            cv2.circle(image,tuple(np.round(uv).astype(int)),67,bgr,-1)
        expected={c:detect(image,g,q,dict(m,color=c)) for c,m in materials.items()}
        with patch.object(g,'undistort',wraps=g.undistort) as wrapped:
            result=detect_all(image,g,q,materials)
            self.assertEqual(wrapped.call_count,1)
        for c in materials:np.testing.assert_allclose(result[c],expected[c])
        self.assertTrue(any(len(rows) for rows in result.values()))

class BackendTests(unittest.TestCase):
    def test_overview_single_request_and_timeout(self):
        import json
        from dynamic_inference import InferenceBackend
        x=controller(True);g=x.g
        g.c['worker_url']='http://unused.invalid'
        backend=InferenceBackend(g.c,detect)
        image=np.zeros((480,640,3),np.uint8)
        calls=[]
        def respond(request,timeout):
            calls.append(request)
            class Response:
                headers={'X-Request-ID':request.get_header('X-request-id')}
                def __enter__(self):return self
                def __exit__(self,*args):pass
                def read(self,*args):return json.dumps({'colors':{'1':[[150,0]]},'calibration_sha256':backend.digest}).encode()
            return Response()
        with patch.dict('os.environ',{'SWUST_WORKER_TOKEN':'offline-test'}), patch('dynamic_inference.urlopen',side_effect=respond):
            result=backend.detect_all(image,g,x.overview_pose)
        self.assertEqual(len(calls),1)
        self.assertEqual(calls[0].get_header('X-color'),'*')
        np.testing.assert_equal(result['1'],[[150,0]])
        with patch.dict('os.environ',{'SWUST_WORKER_TOKEN':'offline-test'}), patch('dynamic_inference.urlopen',side_effect=TimeoutError):
            self.assertEqual(backend.detect_all(image,g,x.overview_pose),{})
        with patch('dynamic_pick_service.detect_all',return_value={'1':[]}) as local:
            self.assertEqual(backend.detect_all(image,g,x.overview_pose),{'1':[]})
            local.assert_called_once()

if __name__=='__main__':unittest.main()
