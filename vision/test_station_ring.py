"""Station alignment must use the middle printed ring and fail closed."""

from station_failure_writer import StationFailureWriter
import unittest
import ast
import os
import time
import json
import tempfile
from pathlib import Path
from unittest.mock import Mock, patch

import cv2
import numpy as np

from station_ring import (find_station_center, fine_station_crop,
                          coarse_packet_center, station_coarse_packet,
                          station_undistort, station_fine_packet)


class StationRingTests(unittest.TestCase):
    def test_1080p_lighting_retry_keeps_full_source(self):
        import station_ring as ring
        image = np.full((1080, 1920, 3), 210, np.uint8)
        with patch.object(ring, '_threshold_ring_candidates', return_value=[]), patch.object(ring.cv2, 'HoughCircles', return_value=None):
            self.assertIsNone(ring.find_station_center(image))

    def test_1080p_seed_retry_keeps_full_source(self):
        import station_ring as ring
        image = np.full((1080, 1920, 3), 210, np.uint8)
        with patch.object(ring, '_threshold_ring_candidates', return_value=[(150,240,50),(320,240,50)]), patch.object(ring.cv2, 'HoughCircles', return_value=None):
            self.assertIsNone(ring.find_station_center(image))

    def test_intact_ground_ring_with_digit_skips_occlusion_scan(self):
        import station_ring as ring
        image = np.full((480, 640, 3), 210, np.uint8)
        for radius in (35, 48, 60):
            cv2.circle(image, (320, 140), radius, (40, 40, 40), 3)
        cv2.putText(image, '2', (306, 154), cv2.FONT_HERSHEY_SIMPLEX,
                    1.1, (40, 40, 40), 3)
        with patch.object(ring, '_occluded_ring_contours',
                          side_effect=AssertionError('intact ring needs no arc scan')):
            center, accepted = ring.refine_ring_center(image, (320, 140, 60))
        self.assertTrue(accepted)
        self.assertAlmostEqual(center[0], 320, delta=.5)
        self.assertAlmostEqual(center[1], 140, delta=.5)

    def test_nested_shadow_steps_are_not_printed_rings(self):
        from station_ring import refine_ring_center
        image=np.full((480,640,3),180,np.uint8)
        for radius,value in ((60,130),(48,100),(35,70)):
            cv2.circle(image,(320,140),radius,(value,value,value),-1)
        self.assertFalse(refine_ring_center(image,(320,140,60))[1])
        self.assertIsNone(find_station_center(image))

    def test_real_ring_under_directional_shadow_stays_at_ground_center(self):
        image=np.full((480,640,3),180,np.uint8)
        for x in (113,320,523):
            for radius in (35,48,60):cv2.circle(image,(x,140),radius,(65,65,65),3)
        image[:,250:360]=(image[:,250:360].astype(float)*.55).astype(np.uint8)
        result=find_station_center(image)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'],320,delta=2)
        self.assertAlmostEqual(result['v'],140,delta=2)
        self.assertLess(abs(result['line_angle_deg']),.5)

    def test_station_target_uses_vertical_distance_to_disambiguate_rows(self):
        image=np.full((480,640,3),180,np.uint8)
        candidates=[]
        for middle,y in ((320,80),(330,260)):
            for x in (middle-200,middle,middle+200):
                for radius in (35,48,60):cv2.circle(image,(x,y),radius,(65,65,65),3)
                candidates.append((x,y,60))
        with patch('station_ring.cv2.HoughCircles',return_value=np.array([candidates],np.float32)):
            result=find_station_center(image,target=(320,260))
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'],330,delta=2)
        self.assertAlmostEqual(result['v'],260,delta=2)

    def test_fine_roi_correction_is_pixel_identical_to_full_native_crop(self):
        from station_ring import fine_station_roi
        image = np.random.RandomState(7).randint(0, 256, (2464, 3264, 3), dtype=np.uint8)
        matrix = np.array([[500.,0,320],[0,510,240],[0,0,1]])
        distortion = np.array([-0.15,0.035,0.001,-0.001,0.])
        corrected = station_undistort(image, matrix, distortion)
        for target in ((340,140),(320,240)):
            roi = fine_station_roi(image.shape, target)
            with patch('station_ring.cv2.remap', wraps=cv2.remap) as remap:
                actual = station_undistort(image, matrix, distortion, roi=roi)
            self.assertEqual(remap.call_args[0][1].shape[:2], (1080,1920))
            np.testing.assert_array_equal(actual, fine_station_crop(corrected, target))


    def test_reflective_middle_ring_remains_confirmable_across_real_frames(self):
        from station_ring import refine_ring_center
        folder=Path(__file__).with_name('testdata')
        frames=[cv2.imread(str(folder/name)) for name in
                ('station_middle_lighting_a.jpg','station_middle_lighting_b.jpg')]
        results=[]
        previous=None
        for frame in frames:
            result=find_station_center(frame,previous=previous)
            self.assertIsNotNone(result)
            self.assertEqual(len(result['circles']),3)
            self.assertAlmostEqual(result['u'],338,delta=5)
            self.assertAlmostEqual(result['v'],184,delta=5)
            previous=result['circles'];results.append(result)
        self.assertLess(np.hypot(results[0]['u']-results[1]['u'],
                                 results[0]['v']-results[1]['v']),4)
        self.assertLess(abs(results[0]['line_angle_deg']-results[1]['line_angle_deg']),1.2)
        # An absent middle circle must not be inferred from the visible pair.
        missing=frames[1].copy();missing[530:1330,1300:2150]=160
        self.assertIsNone(find_station_center(missing))

    def test_lighting_retry_does_not_accept_single_native_disc(self):
        from station_ring import refine_ring_center
        y,x=np.indices((1000,1000))
        gray=np.clip(140+70*x/1000-50*np.exp(-((x-540)/220)**2),0,255).astype(np.uint8)
        image=cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)
        cv2.circle(image,(500,500),180,(35,35,35),-1)
        self.assertFalse(refine_ring_center(image,(500,500,180))[1])


    def test_jetson_large_outline_seed_on_reflective_middle_ring(self):
        from station_ring import refine_ring_center
        image = cv2.imread(str(Path(__file__).with_name('testdata') /
                               'station_glare_native_crop.jpg'))
        # Seed emitted by Jetson OpenCV on the actual three-ring capture.
        center, accepted = refine_ring_center(image, (399.55, 401.82, 284.15))
        self.assertTrue(accepted)
        self.assertAlmostEqual(center[0], 400, delta=5)
        self.assertAlmostEqual(center[1], 408, delta=9)
        self.assertEqual(center[2], 284.15)

    def test_station_failure_archive_is_bounded_and_has_metadata(self):
        from station_ring import save_station_failure
        with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as folder:
            image = np.zeros((20, 30, 3), np.uint8)
            for index in range(14):
                saved = save_station_failure(image, dict(frames_read=index), folder)
            records = list(Path(folder).glob('*.json'))
            self.assertEqual(len(records), 12)
            self.assertEqual(len(list(Path(folder).glob('*.jpg'))), 12)
            details = json.loads(Path(saved).with_suffix('.json').read_text())
            self.assertEqual(details['frames_read'], 13)
            self.assertEqual(details['image'], Path(saved).name)
            self.assertIsNone(save_station_failure(None, {}, folder))




    def test_packet_coordinates_are_python_ints_on_legacy_numpy(self):
        class LegacyFloat(float):
            def __round__(self,*args):return float(super().__round__(*args))
        u,v=coarse_packet_center((LegacyFloat(364.89),LegacyFloat(147.69)))
        self.assertIs(type(u),int)
        self.assertIs(type(v),int)
        packet=station_coarse_packet(dict(u=LegacyFloat(364.89),v=LegacyFloat(147.69),line_angle_deg=-1.8))
        self.assertEqual(len(packet),15)
        self.assertEqual(packet,'034102462A-0018')

    def test_coarse_tracks_current_three_rings_then_falls_back_after_shift(self):
        from unittest.mock import patch
        image=np.full((480,640,3),180,np.uint8)
        for x in (113,320,523):
            for radius in (32,46,60):
                cv2.circle(image,(x,140),radius,(25,25,25),3)
        first=find_station_center(image)
        with patch('station_ring.cv2.HoughCircles',side_effect=AssertionError('tracking must skip Hough')):
            second=find_station_center(image,previous=first['circles'])
        self.assertAlmostEqual(second['u'],first['u'],delta=3)
        self.assertEqual(len(second['circles']),3)
        shifted=np.roll(image,40,axis=1)
        moved=find_station_center(shifted,previous=first['circles'])
        self.assertIsNotNone(moved)
        self.assertEqual(len(moved['circles']),3)
        self.assertAlmostEqual(moved['u'],first['u']+40,delta=3)
        self.assertAlmostEqual(moved['v'],first['v'],delta=3)

    def test_outside_third_search_does_not_require_pair_on_same_side(self):
        from station_ring import clipped_ring_search
        for rows,direction in (([(270,140,58),(474,136,58)],1),
                               ([(165,140,58),(369,144,58)],-1)):
            result=clipped_ring_search(rows)
            self.assertEqual(result['kind'],'search')
            self.assertGreater(direction*result['search_mm'],0)
        self.assertIsNone(clipped_ring_search([(200,140,50),(400,140,50)]))
        self.assertIsNone(clipped_ring_search([(200,140,50)]))
        image=cv2.imread(str(Path(__file__).with_name('testdata')/'station_short_right_arc.jpg'))
        result=find_station_center(image)
        self.assertIsNotNone(result)
        if result.get('kind')=='search':
            self.assertGreater(result['search_mm'],0)
        else:
            self.assertEqual(len(result['circles']),3)

    def test_clipped_third_ring_is_measured_before_line_alignment(self):
        image=cv2.imread(str(Path(__file__).with_name('testdata')/'station_two_rings_left_edge.jpg'))
        for frame,expected in ((image,181),(cv2.flip(image,1),458)):
            result=find_station_center(frame)
            self.assertIsNotNone(result)
            self.assertEqual(len(result['circles']),3)
            self.assertAlmostEqual(result['u'],expected,delta=5)
            self.assertLess(abs(result['line_angle_deg']),3)
            self.assertIn('2A',station_coarse_packet(result))
        # Erase the third arc: pair geometry alone must not create a circle.
        erased=image.copy();erased[:,:450]=erased[:,600:601]
        missing=find_station_center(erased)
        self.assertTrue(missing is None or missing.get('kind')=='search')

    def test_native_laminate_weave_keeps_the_middle_ground_ring(self):
        from station_ring import refine_ring_center
        image=cv2.imread(str(Path(__file__).with_name('testdata')/'station_laminate_native_crop.jpg'))
        center,accepted=refine_ring_center(image,(397.84,388.7,299.955))
        self.assertTrue(accepted)
        self.assertAlmostEqual(center[0],397.84,delta=4)
        self.assertAlmostEqual(center[1],388.7,delta=4)

    def test_raised_offset_tops_do_not_replace_exposed_ground_rings(self):
        image = np.full((480, 640, 3), 180, np.uint8)
        for x in (113, 320, 523):
            for radius in (48, 60):
                cv2.circle(image, (x, 180), radius, (50, 50, 50), 3)
            # Raised tops shift towards the camera in the image. Ground
            # outer rings remain exposed around them.
            cv2.circle(image, (x+8, 168), 32, (150, 90, 20), -1)
            cv2.circle(image, (x+8, 168), 32, (15, 15, 15), 2)
        result = find_station_center(image)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 320, delta=2)
        self.assertAlmostEqual(result['v'], 180, delta=2)

    def test_fine_rejects_material_disc_without_ground_edges(self):
        image = np.full((1080, 1920, 3), 180, np.uint8)
        cv2.circle(image, (955, 519), 120, (30, 90, 160), -1)
        self.assertIsNone(find_station_center(image, fine=True))

    def test_fine_exposed_outer_arcs_with_occlusion(self):
        image = np.full((1080, 1920, 3), 180, np.uint8)
        for radius in (145, 180):
            cv2.circle(image, (955, 519), radius, (50, 50, 50), 5)
        cv2.circle(image, (975, 489), 100, (150, 90, 20), -1)
        # An obstacle covers roughly a quarter of both outer contours.
        cv2.rectangle(image, (955, 519), (1170, 730), (180, 180, 180), -1)
        result = find_station_center(image, fine=True)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 955, delta=3)
        self.assertAlmostEqual(result['v'], 519, delta=3)

    def test_fine_refines_original_pixels_despite_biased_small_hough(self):
        image = np.full((1080, 1920, 3), 125, np.uint8)
        center = (int(955.25 * 16), int(519.625 * 16))
        for radius in (120, 180):
            cv2.circle(image, center, radius * 16, (55, 55, 55), 5,
                       lineType=cv2.LINE_AA, shift=4)
        biased = np.array([[[960 / 3, 514 / 3, 60]]], np.float32)
        with patch('station_ring.cv2.HoughCircles', return_value=biased):
            result = find_station_center(image, fine=True)
        self.assertGreater(result['refined_candidates'], 0)
        self.assertAlmostEqual(result['u'], 955.25, delta=0.75)
        self.assertAlmostEqual(result['v'], 519.625, delta=0.75)

    def test_fine_refines_oblique_concentric_edges(self):
        image = np.full((1080, 1920, 3), 125, np.uint8)
        for axes in ((120, 100), (180, 150)):
            cv2.ellipse(image, (955, 519), axes, 12, 0, 360, (55, 55, 55), 5)
        biased = np.array([[[960 / 3, 514 / 3, 58]]], np.float32)
        with patch('station_ring.cv2.HoughCircles', return_value=biased):
            result = find_station_center(image, fine=True)
        self.assertGreater(result['refined_candidates'], 0)
        self.assertAlmostEqual(result['u'], 955, delta=0.75)
        self.assertAlmostEqual(result['v'], 519, delta=0.75)

    def test_noncollinear_false_triple_is_rejected(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        false = np.array([[[113, 100, 48], [320, 145, 48], [523, 100, 48]]], np.float32)
        with patch('station_ring.cv2.HoughCircles', return_value=false):
            self.assertIsNone(find_station_center(image))

    def test_coarse_fits_native_sensor_before_returning_working_coordinates(self):
        image = np.full((2464, 3264, 3), 125, np.uint8)
        for x in (113, 320, 523):
            native = (round((x-2+0.5)*3264/636-0.5), round(140.5*2464/480-0.5))
            for radius in (180, 248, 308):
                cv2.circle(image, native, radius, (55, 55, 55), 7)
        biased = np.array([[[114.4, 139, 60], [321.4, 139, 60], [524.4, 139, 60]]], np.float32)
        with patch('station_ring.cv2.HoughCircles', return_value=biased):
            result = find_station_center(image)
        self.assertEqual(result['refined_candidates'], 3)
        self.assertAlmostEqual(result['u'], 320, delta=0.4)
        self.assertAlmostEqual(result['v'], 140, delta=0.4)

    def test_undistortion_moves_distorted_point_back_to_calibrated_pixel(self):
        matrix = np.array([[500., 0, 320], [0, 500., 240], [0, 0, 1]])
        distortion = np.array([-0.2, 0.04, 0, 0, 0.0])
        distorted = cv2.projectPoints(np.array([[[0.16, -0.08, 1.]]]),
                                     np.zeros(3), np.zeros(3), matrix, distortion)[0][0, 0]
        image = np.zeros((480, 640, 3), np.uint8)
        cv2.circle(image, tuple(np.round(distorted * 16).astype(int)), 5*16,
                   (255, 255, 255), -1, shift=4)
        corrected = station_undistort(image, matrix, distortion)
        moments = cv2.moments(corrected[:, :, 0])
        self.assertAlmostEqual(moments['m10']/moments['m00'], 400, delta=0.7)
        self.assertAlmostEqual(moments['m01']/moments['m00'], 200, delta=0.7)

    def test_native_intrinsics_remove_working_letterbox_padding(self):
        matrix = np.array([[503., 0, 320], [0, 501., 240], [0, 0, 1]])
        image = np.zeros((2464, 3264, 3), np.uint8)
        with patch('station_ring._undistort_key', None), \
                patch('station_ring._undistort_maps', None), \
                patch('station_ring.cv2.initUndistortRectifyMap', return_value=(None, None)) as maps, \
                patch('station_ring.cv2.remap', return_value=image):
            station_undistort(image, matrix, np.zeros(5))
            station_undistort(image, matrix, np.zeros(5))
            self.assertEqual(maps.call_count, 1)
            native_matrix = maps.call_args[0][0]
            self.assertAlmostEqual(native_matrix[0, 2], (320-2+0.5)*3264/636-0.5)
            self.assertAlmostEqual(native_matrix[1, 2], 240.5*2464/480-0.5)

    def test_coarse_chooses_middle_of_three_dim_rings(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        for x, y in ((113, 89), (320, 80), (523, 71)):
            for radius in (35, 48, 60):
                cv2.circle(image, (x, y), radius, (70, 70, 70), 2)
        result = find_station_center(image)
        self.assertIsNotNone(result)
        self.assertEqual(len(result['circles']), 3)
        self.assertAlmostEqual(result['u'], 320, delta=8)
        self.assertAlmostEqual(result['v'], 80, delta=8)
        self.assertAlmostEqual(result['line_angle_deg'], -2.5, delta=1.5)

    def test_coarse_rejects_only_side_rings(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        for x, y in ((113, 89), (523, 71)):
            for radius in (35, 48, 60):
                cv2.circle(image, (x, y), radius, (70, 70, 70), 2)
        self.assertIsNone(find_station_center(image))

    def test_coarse_keeps_three_rings_when_chassis_is_tilted(self):
        image = np.full((480, 640, 3), 125, np.uint8)
        for x, y in ((113, 101), (320, 137), (523, 173)):
            for radius in (35, 48, 60):
                cv2.circle(image, (x, y), radius, (70, 70, 70), 2)
        result = find_station_center(image)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['line_angle_deg'], 10, delta=1.5)

    def test_fine_reports_packet_coordinates(self):
        image = np.full((1080, 1920, 3), 125, np.uint8)
        for radius in (120, 180):
            cv2.circle(image, (955, 519), radius, (55, 55, 55), 5)
        result = find_station_center(image, fine=True)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['u'], 955, delta=12)
        self.assertAlmostEqual(result['v'], 519, delta=12)

    def test_fine_crop_puts_material_target_at_fine_packet_origin(self):
        frame = np.zeros((2464, 3264, 3), np.uint8)
        # The shared (340,140) working pixel maps to this sensor location.
        sensor_x = round((340 - 2 + 0.5) * 3264 / 636 - 0.5)
        sensor_y = round(140.5 * 2464 / 480 - 0.5)
        frame[sensor_y, sensor_x] = 255
        crop = fine_station_crop(frame, (340, 140))
        self.assertEqual(crop.shape, (1080, 1920, 3))
        ys, xs = np.where(crop[:, :, 0] > 0)
        self.assertEqual(len(xs), 1)
        self.assertAlmostEqual(xs[0], 955, delta=1)
        self.assertAlmostEqual(ys[0], 519, delta=1)

    def test_coarse_packet_uses_shared_material_target(self):
        self.assertEqual(coarse_packet_center((340, 140), (340, 140)), (316, 238))
        self.assertEqual(coarse_packet_center((320, 80), (340, 140)), (296, 178))
        self.assertEqual(station_coarse_packet(dict(u=320, v=80, line_angle_deg=-2.5),
                                               (340, 140)), '029601782A-0025')

    def test_diagnostic_distinguishes_blank_from_single_ring(self):
        image=np.full((480,640,3),125,np.uint8);diagnostics={}
        self.assertIsNone(find_station_center(image,diagnostics=diagnostics))
        self.assertEqual(diagnostics['ground_rings'],0)
        for radius in (35,48,60):cv2.circle(image,(320,140),radius,(70,70,70),2)
        self.assertIsNone(find_station_center(image,diagnostics=diagnostics))
        self.assertEqual(diagnostics['ground_rings'],1)

    def test_production_fine_corrects_each_capture_only_once(self):
        source=Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8')
        node=next(item for item in ast.parse(source).body
                  if isinstance(item,ast.FunctionDef) and item.name=='run_station_center')
        capture=Mock();capture.isOpened.return_value=True
        capture.read.return_value=(True,np.zeros((2464,3264,3),np.uint8))
        correct=Mock(side_effect=lambda frame,*args:frame)
        crop=Mock(return_value=np.zeros((1080,1920,3),np.uint8))
        detect=Mock(return_value=dict(u=955,v=519,line_angle_deg=.5))
        send=Mock()
        scope=dict(os=os,cv2=cv2,np=np,time=time,cap=capture,cap2=None,
            prepare_raw_camera=Mock(),open_camera=Mock(),RecognitionError=RuntimeError,
            load_station_target=lambda:(340,140),load_height_vision_config=lambda:{},
            station_view=correct,fine_station_crop=crop,station_joint_center=detect,
            station_fine_packet=station_fine_packet,coarse_packet_center=coarse_packet_center,
            send_data=send,MSG_POSITION=ord('P'),MSG_ERROR=ord('E'))
        exec(compile(ast.Module(body=[node],type_ignores=[]),'<station>','exec'),scope)
        self.assertTrue(scope['run_station_center'](Mock(ring=Mock(return_value=capture)), send, 'fine'))
        self.assertEqual(correct.call_count,2)  # Two fresh frames, one correction each.
        self.assertEqual(crop.call_count,2)
        send.assert_called_once_with('095505192A+0005',ord('P'))

    def test_production_sends_median_middle_ring_to_chassis(self):
        source = Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8')
        node = next(item for item in ast.parse(source).body
                    if isinstance(item, ast.FunctionDef) and item.name == 'run_station_center')
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, np.zeros((480, 640, 3), np.uint8))
        readings = [(320, 79), (320, 81)]
        detector = Mock(side_effect=[dict(u=x, v=y, line_angle_deg=-2.5)
                                     for x, y in readings])
        send = Mock()
        scope = dict(os=os, cv2=cv2, np=np, time=time, cap=capture, cap2=None,
                     _station_failure_writer=None,StationFailureWriter=StationFailureWriter,
                     prepare_raw_camera=Mock(), open_camera=Mock(),
                     station_view=lambda frame, fine, target, calibration: frame,
                     load_height_vision_config=lambda: {},
                     find_station_center=detector, send_data=send,
                     load_station_target=lambda: (340, 140),
                     coarse_packet_center=coarse_packet_center,
                     station_coarse_packet=station_coarse_packet,
                     MSG_POSITION=ord('P'), MSG_ERROR=ord('E'),
                     RecognitionError=RuntimeError)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<station>', 'exec'), scope)
        self.assertTrue(scope['run_station_center'](Mock(ring=Mock(return_value=capture)), send, 'coarse'))
        send.assert_called_once_with('029601782A-0025', ord('P'))
        self.assertEqual(detector.call_count, 2)
        def blank(frame,**kw):kw['diagnostics']['ground_rings']=0
        detector.reset_mock();send.reset_mock();detector.side_effect=blank
        archive=Mock(return_value=None)
        scope.update(save_station_failure=archive,Path=Path,__file__=__file__)
        self.assertFalse(scope['run_station_center'](Mock(ring=Mock(return_value=capture)), send, 'coarse'))
        send.assert_called_once_with('000000004N',ord('P'))
        self.assertEqual(detector.call_count,3)
        scope['_station_failure_writer'].queue.join()
        self.assertEqual(archive.call_args[0][1]['reason'],'no_ground_ring')

    def test_production_confirms_pair_before_search(self):
        source = Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8')
        node = next(item for item in ast.parse(source).body
                    if isinstance(item, ast.FunctionDef) and item.name == 'run_station_center')
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, np.zeros((480, 640, 3), np.uint8))
        readings = [(320, 79), (320, 81)]
        detector = Mock(side_effect=[dict(u=x, v=y, line_angle_deg=-2.5, kind='search', search_mm=94.4)
                                     for x, y in readings])
        send = Mock()
        scope = dict(os=os, cv2=cv2, np=np, time=time, cap=capture, cap2=None,
                     _station_failure_writer=None,StationFailureWriter=StationFailureWriter,
                     prepare_raw_camera=Mock(), open_camera=Mock(),
                     station_view=lambda frame, fine, target, calibration: frame,
                     load_height_vision_config=lambda: {},
                     find_station_center=detector, send_data=send,
                     load_station_target=lambda: (340, 140),
                     coarse_packet_center=coarse_packet_center,
                     station_coarse_packet=station_coarse_packet,
                     MSG_POSITION=ord('P'), MSG_ERROR=ord('E'),
                     RecognitionError=RuntimeError)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<station>', 'exec'), scope)
        self.assertTrue(scope['run_station_center'](Mock(ring=Mock(return_value=capture)), send, 'coarse'))
        send.assert_called_once_with('000000003S+0944', ord('P'))
        self.assertEqual(detector.call_count, 2)
        detector.reset_mock();send.reset_mock()
        detector.side_effect=[dict(u=320,v=80,line_angle_deg=0,kind='search',search_axis=axis,search_mm=distance)
                              for axis,distance in [('x',94.4),('y',-139),('y',-141)]]
        self.assertTrue(scope['run_station_center'](Mock(ring=Mock(return_value=capture)), send, 'coarse'))
        send.assert_called_once_with('000000003V-1400',ord('P'))
        self.assertEqual(detector.call_count,3)

    def test_fine_uses_two_stable_frames(self):
        source = Path(__file__).with_name('vision_targets.py').read_text(encoding='utf-8')
        node = next(item for item in ast.parse(source).body
                    if isinstance(item, ast.FunctionDef) and item.name == 'run_station_center')
        capture = Mock()
        capture.isOpened.return_value = True
        capture.read.return_value = (True, np.zeros((1080, 1920, 3), np.uint8))
        detector = Mock(side_effect=[dict(u=x, v=y,line_angle_deg=.7) for x, y in
                                     [(954, 518), (956, 520)]])
        send = Mock()
        scope = dict(os=os, cv2=cv2, np=np, time=time, cap=capture, cap2=None,
                     _station_failure_writer=None,StationFailureWriter=StationFailureWriter,
                     prepare_raw_camera=Mock(), open_camera=Mock(),
                     station_view=lambda frame, fine, target, calibration: frame,
                     load_height_vision_config=lambda: {},
                     find_station_center=detector, send_data=send,
                     station_joint_center=lambda *args,**kwargs:detector(),
                     station_fine_packet=station_fine_packet,
                     load_station_target=lambda: (340, 140),
                     coarse_packet_center=coarse_packet_center,
                     station_coarse_packet=station_coarse_packet,
                     MSG_POSITION=ord('P'), MSG_ERROR=ord('E'),
                     RecognitionError=RuntimeError)
        exec(compile(ast.Module(body=[node], type_ignores=[]), '<station>', 'exec'), scope)
        self.assertTrue(scope['run_station_center'](Mock(ring=Mock(return_value=capture)), send, 'fine'))
        send.assert_called_once_with('095505192A+0007', ord('P'))
        self.assertEqual(detector.call_count, 2)


if __name__ == '__main__':
    unittest.main()
