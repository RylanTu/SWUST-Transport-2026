"""Measured board placements cover the image and feed the grasp mapper."""
import tempfile
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calibration_workflow import Workflow
from height_grasp import solve


class PlaneCoverageTest(unittest.TestCase):
    def test_twelve_board_positions_preserve_numeric_point_order(self):
        with tempfile.TemporaryDirectory() as folder:
            workflow = Workflow(Path(folder) / 'workflow.json')
            workflow.edit('point', {
                'index': 105, 'u': 500, 'v': 400,
                'board_offset_x_mm': -80,
                'board_offset_y_mm': 300,
            })
            point = workflow.data['points'][0]
            self.assertEqual((point['id'], point['x_mm'], point['y_mm'], point['role']),
                             ('P105', 80, 380, 'check'))
            workflow.edit('point', {'index': 180, 'u': 500, 'v': 400})
            workflow.edit('point', {'index': 99, 'u': 500, 'v': 400})
            self.assertEqual([p['id'] for p in workflow.data['points']], ['P99', 'P105', 'P180'])
            with self.assertRaisesRegex(ValueError, '1至180'):
                workflow.edit('point', {'index': 181, 'u': 500, 'v': 400})
            workflow.edit('clear_board', {'board': 12})
            self.assertEqual([p['id'] for p in workflow.data['points']], ['P99', 'P105'])

    def test_inset_frame_requires_measured_corner_coverage(self):
        with tempfile.TemporaryDirectory() as folder:
            workflow = Workflow(Path(folder) / 'workflow.json')
            for placement, (offset_x, offset_y) in enumerate(((0, 0), (420, 0), (0, 340), (420, 340))):
                for local in range(15):
                    x = (local % 5) * 40 + offset_x
                    y = (local // 5) * 40 + offset_y
                    workflow.edit('point', {'index': placement * 15 + local + 1,
                                            'u': x + 30, 'v': y + 30,
                                            'board_offset_x_mm': offset_x,
                                            'board_offset_y_mm': offset_y})
                workflow.edit('fit_plane', {})
                self.assertEqual(workflow.data['plane']['metrics']['inner_frame_ready'], placement == 3)
            self.assertTrue(all(p['inside_sampled_hull'] for p in
                                workflow.data['plane']['metrics']['frame_targets']))

    def test_plane_check_error_limit_is_ten_mm(self):
        with tempfile.TemporaryDirectory() as folder:
            workflow = Workflow(Path(folder) / 'workflow.json')
            for local in range(15):
                x = (local % 5) * 40
                y = (local // 5) * 40
                workflow.edit('point', {
                    'index': local + 1,
                    'u': x + 100 + (9 if local >= 10 else 0),
                    'v': y + 100,
                })
            workflow.edit('fit_plane', {})
            self.assertAlmostEqual(workflow.data['plane']['metrics']['check']['max_mm'], 9, places=2)
            workflow.edit('point', {'index': 11, 'u': 111, 'v': 180})
            with self.assertRaisesRegex(ValueError, '超过10mm'):
                workflow.edit('fit_plane', {})

    def test_multiple_board_positions_and_grasp_hull(self):
        with tempfile.TemporaryDirectory() as folder:
            workflow = Workflow(Path(folder) / 'workflow.json')
            workflow.data['lens'] = {
                'matrix': [[500, 0, 320], [0, 500, 240], [0, 0, 1]],
                'distortion': [[0, 0, 0, 0, 0]],
            }
            workflow.data['undistort'] = True
            workflow.edit('reference', {
                'origin_x_mm': 0, 'origin_y_mm': 0, 'height_mm': 0,
            })
            for placement, (offset_x, offset_y) in enumerate(
                ((0, 0), (250, 0), (0, 220), (250, 220))
            ):
                for local in range(15):
                    x = (local % 5) * 40 + offset_x
                    y = (local // 5) * 40 + offset_y
                    workflow.edit('point', {
                        'index': placement * 15 + local + 1,
                        'u': x + 100, 'v': y + 100,
                        'board_offset_x_mm': offset_x,
                        'board_offset_y_mm': offset_y,
                    })
            workflow.edit('fit_plane', {})
            self.assertLess(workflow.data['plane']['metrics']['check']['max_mm'], 0.01)
            self.assertGreater(workflow.data['plane']['metrics']['coverage_percent'], 30)
            arm_sample = workflow.arm_xy_sample(200, 200, 40, 180)
            self.assertAlmostEqual(arm_sample['x_mm'], 100)
            self.assertAlmostEqual(arm_sample['y_mm'], 100)
            workflow.data['arm_xy_fit'] = {
                'mapping_source': 'measured_plane',
                'pivot_x_mm': 0, 'pivot_y_mm': -100,
                'reach_offset_mm': 50, 'reach_per_push': 1,
                'yaw_center_deg': 180, 'yaw_sign': -1,
                'measured_push_min_mm': 0, 'measured_push_max_mm': 300,
            }
            workflow.edit('fit_plane', {})
            self.assertIsNotNone(workflow.data['arm_xy_fit'])
            circular = workflow.circular_solve(200, 200)
            self.assertAlmostEqual(circular['x_mm'], 100)
            self.assertAlmostEqual(circular['y_mm'], 100)
            self.assertAlmostEqual(circular['radius_mm'], (100**2 + 200**2)**0.5)
            self.assertAlmostEqual(circular['push_mm'], circular['radius_mm'] - 50)
            self.assertAlmostEqual(circular['yaw_deg'], 180 - 26.5650511771, places=5)
            raised = workflow.circular_solve(200, 200, target_height_mm=100,
                                             camera_x_mm=0, camera_y_mm=-100,
                                             camera_height_mm=330)
            self.assertAlmostEqual(raised['x_mm'], 100 * 230 / 330)
            self.assertAlmostEqual(raised['y_mm'], -100 + 200 * 230 / 330)
            fitted = workflow.circular_solve(600, 450)
            self.assertFalse(fitted['inside_sampled_hull'])
            self.assertFalse(fitted['preview_only'])
            with self.assertRaisesRegex(ValueError, '范围'):
                workflow.circular_solve(640, 450)
            extrapolated = workflow.circular_solve(600, 450, preview_full_frame=True)
            self.assertFalse(extrapolated['inside_sampled_hull'])
            self.assertGreater(extrapolated['extrapolation_distance_px'], 0)
            self.assertTrue(extrapolated['preview_only'])
            configured = workflow.configure_raw_grasp(0, 200, 330, 145, 37)
            self.assertEqual(configured['mapping_source'], 'measured_plane')
            self.assertEqual(solve(configured, 200, 200, input_undistorted=True)['lift_mm'], 37)
            workflow.edit('height_grasp', {'config': {
                'corners_xy_mm': [[0, 0], [1, 0], [1, 1], [0, 1]],
                'corners_uv': [[2, 0], [637, 0], [637, 479], [2, 479]],
                'camera_x_mm': 0, 'camera_y_mm': -100,
                'camera_height_mm': 330, 'target_height_mm': 100,
                'pivot_x_mm': 0, 'pivot_y_mm': -100,
                'reach_offset_mm': 10, 'reach_per_push': 1,
                'yaw_center_deg': 180, 'yaw_sign': -1,
                'lift_zero_height_mm': 195, 'lift_per_mm': 1,
                'push_min_mm': 1, 'push_max_mm': 500,
                'yaw_min_deg': 0, 'yaw_max_deg': 360,
            }})
            config = workflow.use_plane_for_height_grasp()
            result = solve(config, 200, 200, input_undistorted=True)
            self.assertAlmostEqual(result['x_mm'], 230 / 330 * 100, places=2)
            workflow.data['arm_xy_fit'] = None
            from_saved_geometry = workflow.circular_solve(600, 200)
            self.assertFalse(from_saved_geometry['inside_sampled_hull'])
            self.assertFalse(from_saved_geometry['measured_push_range_known'])
            outside = solve(config, 600, 200, input_undistorted=True)
            self.assertTrue(isinstance(outside['x_mm'], float))
            with self.assertRaisesRegex(ValueError, '画面内'):
                solve(config, 640, 200, input_undistorted=True)
            workflow.edit('point', {
                'index': 1, 'u': 101, 'v': 100,
                'board_offset_x_mm': 0, 'board_offset_y_mm': 0,
            })
            self.assertIsNone(workflow.data['height_grasp'])
            self.assertIsNone(workflow.data['arm_xy_fit'])


if __name__ == '__main__':
    unittest.main()
