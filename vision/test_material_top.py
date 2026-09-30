"""Top/base ambiguity must not produce an alternative alignment target."""
import ast
from collections import defaultdict
from pathlib import Path
import time
import unittest
from unittest.mock import Mock,patch
import cv2
import numpy as np
import recognition as r


class MaterialTopTests(unittest.TestCase):
    def test_bottom_only_is_rejected_and_hough_order_does_not_change_top(self):
        frame=np.full((480,640,3),180,np.uint8)
        cv2.circle(frame,(395,170),47,(25,25,25),-1)
        cv2.circle(frame,(412,149),36,(0,0,230),-1)
        top=[412,149,36];base=[395,170,47]
        for circles in ([base,top],[top,base]):
            with patch.object(cv2,'HoughCircles',return_value=np.array([circles],np.float32)):
                rows=r.material_top_circles(frame)
                self.assertEqual(len(rows),1)
                self.assertAlmostEqual(rows[0]['u'],412,delta=.5)
        with patch.object(cv2,'HoughCircles',return_value=np.array([[base]],np.float32)):
            self.assertEqual(r.material_top_circles(frame),[])

    def test_black_mechanism_is_not_a_default_material_target(self):
        frame=np.full((480,640,3),180,np.uint8)
        cv2.circle(frame,(205,69),30,(20,20,20),-1)
        cv2.circle(frame,(412,149),36,(0,0,230),-1)
        with patch.object(cv2,'HoughCircles',return_value=np.array([[[205,69,30],[412,149,36]]],np.float32)):
            self.assertEqual([row['color'] for row in r.material_top_circles(frame)],['1'])

    def test_smaller_material_and_dim_red_shadow_base(self):
        frame=np.full((480,640,3),140,np.uint8)
        cv2.circle(frame,(310,160),35,(25,25,65),-1)
        cv2.circle(frame,(315,145),24,(60,60,120),-1)
        with patch.object(cv2,'HoughCircles',return_value=np.array([[[310,160,35],[315,145,24]]],np.float32)):
            rows=r.material_top_circles(frame,expected_radius=24)
            self.assertEqual(len(rows),1)
            self.assertAlmostEqual(rows[0]['u'],315,delta=.5)
            self.assertEqual(rows[0]['r'],24)
        with patch.object(cv2,'HoughCircles',return_value=np.array([[[310,160,35]]],np.float32)):
            self.assertEqual(r.material_top_circles(frame),[])

    def test_bright_turntable_does_not_hide_red_top(self):
        frame=np.full((480,640,3),150,np.uint8)
        y,x=np.ogrid[:480,:640];distance=(x-400)**2+(y-150)**2
        frame[(distance<(36*1.16)**2)&(y>154)]=(20,20,60)
        cv2.circle(frame,(400,150),36,(40,40,90),-1)
        with patch.object(cv2,'HoughCircles',return_value=np.array([[[400,150,36]]],np.float32)):
            rows=r.material_top_circles(frame)
            self.assertEqual(len(rows),1)
            self.assertAlmostEqual(rows[0]['u'],400,delta=.5)
            self.assertAlmostEqual(rows[0]['v'],150,delta=.5)

    def test_actual_images_before_and_after_correction_keep_the_top(self):
        folder=Path(__file__).with_name('testdata')
        for filename,target in [('raw_before_correction.jpg',(388.5,146.5)),('raw_after_correction.jpg',(291.5,246.5)),('raw_second_position.jpg',(285.5,232.5)),('raw_reflective_top.jpg',(340.5,163.5))]:
            frame=cv2.imread(str(folder/filename))
            rows=r.material_top_circles(frame)
            red=[row for row in rows if row['color']=='1']
            self.assertEqual(len(red),1)
            self.assertLess((red[0]['u']-target[0])**2+(red[0]['v']-target[1])**2,9)

    def test_mixed_colours_do_not_become_a_material_target(self):
        frame=np.full((480,640,3),180,np.uint8)
        cv2.circle(frame,(400,150),36,(0,0,230),-1)
        yy,xx=np.ogrid[:480,:640]
        frame[((xx-400)**2+(yy-150)**2<36**2)&(xx>400)]=(230,0,0)
        with patch.object(cv2,'HoughCircles',return_value=np.array([[[400,150,36]]],np.float32)):
            self.assertEqual(r.material_top_circles(frame),[])

    def test_legacy_saved_red_config_recognises_reflection_after_upgrade(self):
        import json,tempfile
        with tempfile.TemporaryDirectory() as folder:
            data=r.ColorCalibration.defaults()
            data['groups']['material']['ranges']['1']=json.loads(json.dumps(r.COLORS['1']))
            p=Path(folder)/'colors.json';p.write_text(json.dumps(data),encoding='utf-8')
            calibration=r.ColorCalibration(p)
            self.assertEqual(calibration.saved['groups']['ring'],data['groups']['ring'])
            with patch.object(r,'COLOR_CALIBRATION',calibration):
                frame=cv2.imread(str(Path(__file__).with_name('testdata')/'raw_reflective_top.jpg'))
                red=[row for row in r.material_top_circles(frame) if row['color']=='1']
                self.assertEqual(len(red),1)

    def test_target_lock_rejects_shifted_circle_and_restarts_confirmation(self):
        tree=ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run_wukuaiyuanxin_1')
        top=dict(u=412,v=149,r=36,color='1')
        wrong=dict(u=395,v=165,r=40,color='1')
        sequence=[[top]]*3+[[wrong]]+[[top]]*6
        detect=Mock(side_effect=sequence)
        read=Mock(return_value=np.zeros((480,640,3),np.uint8));send=Mock()
        scope=dict(time=time,cv2=cv2,np=np,cap=Mock(),apply_camera_controls=Mock(),read_raw_frame=read,send_data=send,defaultdict=defaultdict,material_top_circles=detect,RecognitionError=r.RecognitionError)
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<top-lock>','exec'),scope)
        self.assertEqual(scope['run_wukuaiyuanxin_1'](),'1')
        self.assertEqual(read.call_count,8)
        send.assert_called_once_with('04120149136')
