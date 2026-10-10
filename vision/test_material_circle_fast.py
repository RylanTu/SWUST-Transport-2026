import unittest
import ast
from types import SimpleNamespace
from pathlib import Path
from unittest.mock import patch
import cv2
import numpy as np
import recognition as recognition
import material_circle_fast as fast


class FastCircleTests(unittest.TestCase):
    def test_legacy_yellow_keeps_bright_tops_without_expanding_hue_or_custom_bands(self):
        from material_circle_fast import material_color_mask
        hsv=np.array([[[25,255,230],[25,130,140],[35,255,230],[110,255,230]]], dtype=np.uint8)
        old=[([20,90,90],[30,150,175])]
        self.assertEqual(material_color_mask(hsv,'2',old).tolist(),[[255,255,0,0]])
        custom=[([20,90,90],[30,149,175])]
        self.assertEqual(material_color_mask(hsv,'2',custom)[0,0],0)


    def test_dim_desaturated_edge_colours_keep_hue_and_black_boundaries(self):
        # These plausible shaded pixels were outside the strict preset S/V.
        pixels = {'1': (5, 50, 40), '2': (25, 45, 50),
                  '3': (120, 50, 35), '4': (60, 35, 30),
                  '6': (95, 24, 75)}
        for code, pixel in pixels.items():
            hsv = np.array([[pixel]], np.uint8)
            self.assertEqual(int(recognition.color_mask(hsv, code)[0, 0]), 255, code)
            self.assertEqual(int(recognition.color_mask(hsv, code, 'ring')[0, 0]), 0, code)
            self.assertEqual(int(recognition.color_mask(hsv, code, draft=True)[0, 0]), 0, code)
        for pixel in ((95, 0, 180), (95, 10, 180), (95, 50, 10), (120, 100, 180)):
            self.assertEqual(int(recognition.color_mask(np.array([[pixel]], np.uint8), '6')[0, 0]), 0)
        for value in (66, 90, 180):
            self.assertEqual(int(recognition.color_mask(np.array([[[0, 0, value]]], np.uint8), '5')[0, 0]), 0)

    def test_dim_complete_cyan_top_near_image_edge(self):
        frame = np.full((480, 640, 3), 180, np.uint8)
        bgr = cv2.cvtColor(np.array([[[95, 24, 80]]], np.uint8), cv2.COLOR_HSV2BGR)[0, 0]
        cv2.circle(frame, (44, 190), 36, tuple(int(v) for v in bgr), -1)
        rows = fast.target_circles(frame, '6', recognition.material_top_circles,
                                  recognition.color_mask, expected_radius=36)
        self.assertTrue(rows)
        self.assertLess(min(np.hypot(r['u']-44, r['v']-190) for r in rows), 1)

    def test_clipped_cyan_top_is_not_accepted_by_relaxed_colour(self):
        frame = np.full((480, 640, 3), 180, np.uint8)
        cv2.circle(frame, (18, 190), 36, (230, 150, 0), -1)
        with patch.object(cv2, 'HoughCircles', return_value=np.array([[[18, 190, 36]]], np.float32)):
            self.assertEqual(recognition.material_top_circles(frame, 36), [])

    def test_material_camera_is_prewarmed_before_automatic_ready(self):
        tree = ast.parse(Path(__file__).with_name('SWUST2026.py').read_text(encoding='utf-8'))
        handler = next(node for node in tree.body if isinstance(node,ast.ClassDef) and node.name=='SerialInterruptHandler')
        run = next(node for node in handler.body if isinstance(node,ast.FunctionDef) and node.name=='run')
        events = []
        scope = dict(os=SimpleNamespace(name='posix'), cap=None, cap2=None, task_cap=None,
                     ser=SimpleNamespace(is_open=True,port='test',close=lambda:None), MSG_STATUS=83,
                     prepare_task_camera=lambda:events.append('qr'),
                     prepare_raw_camera=lambda:events.append('material'),
                     send_data=lambda *args:events.append('ready'))
        exec(compile(ast.Module(body=[run],type_ignores=[]),'<prewarm>','exec'),scope)
        scope['run'](SimpleNamespace(running=False))
        self.assertEqual(events,['qr','material','ready'])

    def test_subpixel_fit_improves_an_offset_hough_seed(self):
        scale = 8
        canvas = np.full((480*scale, 640*scale, 3), 170, np.uint8)
        actual = (320.25, 200.75)
        cv2.circle(canvas, (round(actual[0]*scale), round(actual[1]*scale)),
                   36*scale, (0, 0, 230), -1)
        frame = cv2.resize(canvas, (640, 480), interpolation=cv2.INTER_AREA)
        # Account for cv2's pixel-centre convention when downsampling.
        actual = np.array(actual) - (scale-1)/(2*scale)
        seed = dict(u=actual[0]+1.2, v=actual[1]-1.2, r=36, color='1')
        fitted = fast.refine_centers(frame, [seed])[0]
        self.assertTrue(fitted.get('refined'))
        self.assertLess(np.linalg.norm(np.array([fitted['u'], fitted['v']])-actual), .4)

    def test_partial_arc_does_not_change_center(self):
        frame = np.zeros((480, 640, 3), np.uint8)
        cv2.ellipse(frame, (320, 200), (36, 36), 0, 0, 90, (255, 255, 255), 1)
        seed = dict(u=321, v=201, r=36)
        self.assertEqual(fast.refine_centers(frame, [seed]), [seed])

    def test_crop_restores_global_coordinates_and_tracks_small_view(self):
        frame = np.full((480, 640, 3), 180, np.uint8)
        cv2.circle(frame, (400, 200), 36, (0, 0, 230), -1)
        sizes = []
        def detector(view, radius, **kwargs):
            sizes.append(view.shape[:2])
            mask = recognition.color_mask(cv2.cvtColor(view, cv2.COLOR_BGR2HSV), '1', 'material')
            m = cv2.moments(mask)
            return [dict(u=m['m10']/m['m00'], v=m['m01']/m['m00'], r=36, color='1')]
        for previous in (None, (400, 200)):
            rows = fast.target_circles(frame, '1', detector, recognition.color_mask, previous=previous)
            self.assertEqual(len(rows), 1)
            self.assertAlmostEqual(rows[0]['u'], 400)
            self.assertAlmostEqual(rows[0]['v'], 200)
        self.assertTrue(all(h*w < 480*640 for h,w in sizes))

    def test_full_search_can_recover_an_absent_colour_mask(self):
        frame = np.zeros((480, 640, 3), np.uint8)
        rows = fast.target_circles(frame, '2', lambda f,r,**kw: [dict(u=10,v=20,r=36,color='2')],
                                  recognition.color_mask, force_full=True)
        self.assertEqual(rows[0]['u'], 10)

    def test_all_six_colours_use_the_same_global_center(self):
        colors = {'1':(0,0,230), '2':(0,230,230), '3':(230,0,0),
                  '4':(0,230,0), '5':(20,20,20), '6':(230,150,0)}
        for code, bgr in colors.items():
            frame = np.full((480,640,3),180,np.uint8)
            cv2.circle(frame,(400,200),36,bgr,-1)
            rows = fast.target_circles(frame,code,recognition.material_top_circles,
                                       recognition.color_mask,expected_radius=36)
            self.assertTrue(rows,code)
            self.assertLess(min(np.hypot(r['u']-400,r['v']-200) for r in rows),1,code)

    def test_maps_reused_and_changed_calibration_invalidates(self):
        matrix = np.eye(3); distortion = np.zeros(5)
        fast._map_key = None
        with patch.object(cv2, 'initUndistortRectifyMap', return_value=('x', 'y')) as build:
            self.assertEqual(fast.undistort_maps(matrix, distortion), ('x', 'y'))
            fast.undistort_maps(matrix.copy(), distortion.copy())
            self.assertEqual(build.call_count, 1)
            matrix[0,0] = 2
            fast.undistort_maps(matrix, distortion)
            self.assertEqual(build.call_count, 2)

    def test_saved_reflective_and_shadowed_faces_keep_same_physical_top(self):
        for name in ('raw_before_correction.jpg', 'raw_after_correction.jpg',
                     'raw_second_position.jpg', 'raw_reflective_top.jpg'):
            frame = cv2.imread(str(Path(__file__).with_name('testdata')/name))
            full = [r for r in recognition.material_top_circles(frame, None, hough_param2=15) if r['color']=='1']
            cropped = fast.target_circles(frame, '1', recognition.material_top_circles,
                                          recognition.color_mask)
            self.assertTrue(full and cropped, name)
            for row in full:
                self.assertLess(min(np.hypot(row['u']-r['u'], row['v']-r['v']) for r in cropped), 3, name)


if __name__ == '__main__':
    unittest.main()
