"""实车配置的离线核对：不打开设备，不以软件可达冒充实车验收。"""
import copy
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from build_raw_pick_runtime import build, enable_trial, raw_parking_geometry
from dynamic_pick_service import DynamicPickService, Geometry


class RawPickConfigTests(unittest.TestCase):
    def test_trial_preserves_stop_thresholds(self):
        config,report=build()
        expected=dict(stop_seconds=.27,stop_speed_mm_s=7.5,stop_spread_mm=1.8)
        config['indexed_search'].update(expected)
        trial,_=enable_trial(config,report)
        for key,value in expected.items():
            self.assertEqual(trial['indexed_search'][key],value)

    @classmethod
    def setUpClass(cls):
        cls.config, cls.report = build()

    def test_disk_center_matches_parking_geometry(self):
        indexed=self.config['indexed_search']
        self.assertEqual(indexed['installation_geometry']['body_disk_edge_gap_mm'],30)
        self.assertAlmostEqual(indexed['rule_layout']['center_xy_mm'][0],232.62275120270732)
        self.assertTrue(self.report['nominal_targets_within_software_limits'])

    def test_disk_intrusion_moves_navigation_not_relative_camera_geometry(self):
        import re
        text=(Path(__file__).resolve().parents[1]/'firmware/app/robot_config.h').read_text(encoding='utf8')
        for intrusion in (75,80,85):
            changed=re.sub(r'(?m)^#define RAW_DISK_FIELD_INTRUSION_MM .*$',
                           f'#define RAW_DISK_FIELD_INTRUSION_MM {intrusion}',text)
            g=raw_parking_geometry(changed)
            self.assertEqual(g['navigation_y_mm'],intrusion+160)
            self.assertEqual(g['navigation_y_mm']-250,intrusion-90)
            self.assertAlmostEqual(g['disk_center_forward_mm'],232.6227512027)

    def test_missing_frame_at_high_pose_only_holds(self):
        service=DynamicPickService(None,MagicMock(),self.config,calibration_trial=True)
        service.port=MagicMock();service.indexed=MagicMock();service.indexed.safe=0
        service.indexed.anchor=None;service.indexed.tracking_stamp=None
        service.indexed.direct_descent_active=False
        service.indexed_pose=np.array([40.,0.,283.5]);service.closing=False
        service.hold(1,2)
        service.indexed.retreat.assert_not_called()
        service.indexed.reset_observation.assert_called_once()
        from dynamic_pick_service import packet
        service.port.write.assert_called_once_with(packet(1,2,0))
        for pose,closing in (([40.,2.,283.5],False),([40.,0.,283.5],True)):
            service.port.reset_mock();service.indexed.retreat.reset_mock()
            service.indexed_pose=np.array(pose);service.closing=closing
            service.indexed.retreat.return_value=(5,np.array([40.,0.,283.5]))
            service.hold(1,3)
            service.indexed.retreat.assert_called_once()

    def test_clock_reanchor_waits_and_preserves_session(self):
        c,_=enable_trial(self.config,self.report)
        port=MagicMock();svc=DynamicPickService(MagicMock(),port,c,calibration_trial=True)
        with patch('dynamic_pick_service.LatestFrame') as reader, patch('dynamic_pick_service.time.monotonic',return_value=9.9) as clock:
            reader.return_value.snapshot.return_value=None
            svc.handle('#D,1,1,1,900,40,0,283.5,0,0,5')
            clock.return_value=10.080
            svc.handle('#D,1,2,1,1000,40,0,283.5,0,0,5')
            old_history=svc.history
            clock.return_value=10.120
            svc.handle('#D,1,3,1,1120,40,0,283.5,0,0,5')
            self.assertEqual(svc.session,1)
            self.assertIsNot(svc.history,old_history)
            from dynamic_pick_service import packet
            self.assertEqual(port.write.call_args.args[0],packet(1,3,0))
            clock.return_value=10.163
            svc.handle('#D,1,4,1,1163,40,0,283.5,0,0,5')
            self.assertEqual(svc.session,1)

    def test_center_overview_precedes_stop_traversal(self):
        self.assertTrue(self.config['indexed_search']['overview_enabled'])

    def test_firmware_observer_matches_vision_and_raw_node_offset(self):
        import re
        root=Path(__file__).resolve().parents[1]
        text=(root/'firmware/app/robot_config.h').read_text(encoding='utf8')
        def number(name):
            return float(re.search(r'#define '+name+r' ([0-9.]+)f',text)[1])
        q=self.report['overview_pose']
        self.assertAlmostEqual(118.8+(self.config['indexed_search']['installation_geometry']['body_disk_edge_gap_mm']-40)/self.config['push_scale'],q[0],delta=.05)
        self.assertAlmostEqual(number('RAW_PICK_OBSERVE_YAW_DEG'),q[2],delta=.05)
        self.assertRegex(text,r'#define NAV_RAW_TASK_X NAV_GRID_X1')
        self.assertRegex(text,r'(?m)^#define NAV_GRID_X1 \(1200 - 5\)$')
        main=(root/'firmware/app/main.c').read_text(encoding='utf8')
        self.assertIn('push=target==ST_RAW ? (DYNAMIC_GRASP_ENABLED ? RAW_PICK_OBSERVE_PUSH_MM:',main)
        runtime=(root/'firmware/app/dynamic_pick_runtime.h').read_text(encoding='utf8')
        self.assertIn('move_all(RAW_PICK_OBSERVE_PUSH_MM,',runtime)

    def test_old_firmware_inverse_matches_new_coordinate_system(self):
        g=Geometry(self.config)
        # 固件旧坐标右/前 -> 运行视觉前/左，不能把旧负号直接照抄。
        for right,forward in ((0,122.6227512),(-86.60254,272.62275),(86.60254,272.62275)):
            old_push=(math.hypot(right,forward)-115.74828255)/1.059669354
            old_yaw=283.5-math.degrees(math.atan2(right,forward))
            actual=g.inverse([forward,-right],132,283.5)
            np.testing.assert_allclose(actual,[old_push,18,old_yaw],atol=1e-7)

    def test_scaled_forward_inverse_roundtrip(self):
        g=Geometry(self.config)
        for push in (1,55,115,200):
            for yaw in (155.2,265.9,283.5,301.1):
                pose=[push,18,yaw]
                point=g.tool(pose)[:3,3]
                np.testing.assert_allclose(g.inverse(point[:2],point[2],yaw),pose,atol=1e-7)

    def test_invalid_scale_rejected_and_legacy_unit_scale_preserved(self):
        for value in (0,-1,float('nan'),float('inf')):
            c=copy.deepcopy(self.config);c['push_scale']=value
            with self.assertRaises(ValueError): Geometry(c)
        c=copy.deepcopy(self.config);c.pop('push_scale')
        self.assertAlmostEqual(Geometry(c).tool([100,0,283.5])[0,3],215.74828255)

    def test_rule_targets_within_limits_without_extra_25(self):
        self.assertTrue(self.report['nominal_targets_within_software_limits'])
        self.assertAlmostEqual(self.config['base_radius_mm'],115.74828255)
        self.assertEqual(self.config['validated_joint_box'][0],[1,200])
        self.assertEqual(self.report['descent_mm'],38)
        for q in self.report['grasp_poses']: self.assertEqual(q[1],38)

    def test_trial_reaches_configured_depth_at_every_stop_before_closing(self):
        from indexed_stop_pick import IndexedStopPick
        c,report=enable_trial(self.config,self.report)
        self.assertEqual(report['trial_descent_mm_by_stop'],[45.,38.,38.])
        service=DynamicPickService(None,None,c,calibration_trial=True);service.load()
        for stop, depth in enumerate((45.,38.,38.)):
            with self.subTest(stop=stop):
                planner=IndexedStopPick(c['indexed_search'],service.geometry,service.limits,calibration_trial=True)
                planner.overview_pending=False
                pose=planner.observers[stop].copy()
                for n in range(40):
                    stamp=n*.15
                    action,pose=planner.step(pose,stamp,[planner.centers[stop]],stamp+.12,c['materials']['1'])
                    if action==2:
                        break
                self.assertEqual(action,2)
                self.assertAlmostEqual(pose[1],depth)
                if stop == 0:
                    planner.index = 1  # 跟踪过程中扇区变化，闭爪仍按已锁定的45mm完成。
                    action,_ = planner.direct_step(pose,pose,planner.centers[0],
                                                  c['materials']['1']['grasp_z_mm'],True,True)
                    self.assertEqual(action,4)

    def test_real_mapping_projection_all_observers(self):
        g=Geometry(self.config)
        for pose in self.report['observer_poses']+self.report['grasp_poses']:
            tool=g.tool(pose)[:3,3]
            point=np.array([tool[0],tool[1],140])
            pixel=g.project(point,pose)
            np.testing.assert_allclose(g.plane_point(pixel,pose,140),point,atol=1e-6)

    def test_missing_evidence_cannot_start_even_trial(self):
        self.assertFalse(self.config['timing_validated'])
        self.assertFalse(self.config['swept_volume_validated'])
        with self.assertRaisesRegex(ValueError,'timing_validated'):
            DynamicPickService(None,None,self.config,calibration_trial=True).load()

    def test_trial_cannot_be_used_as_formal(self):
        with self.assertRaises(ValueError):
            DynamicPickService(None,None,self.config).load()

    def test_serial_handshake_has_no_local_os_shadowing(self):
        from SWUST2026 import VisionService
        svc=VisionService(MagicMock(),cameras=MagicMock(),scanner=MagicMock())
        svc.serial=MagicMock()
        svc.handle_command('h')
        self.assertEqual(svc.serial.send.call_args[0][0],'ready')

    def test_authorized_trial_loads_without_faking_validation(self):
        c,r=enable_trial(self.config,self.report)
        self.assertTrue(r['ready_for_authorized_trial'])
        self.assertFalse(c['timing_validated'])
        self.assertFalse(c['swept_volume_validated'])
        self.assertFalse(c['capture_validated'])
        svc=DynamicPickService(None,None,c,calibration_trial=True);svc.load()
        self.assertTrue(svc.unverified_indexed_trial)

    def test_explicit_policy_and_both_trial_switches_required(self):
        c,_=enable_trial(self.config,self.report)
        with self.assertRaises(ValueError): DynamicPickService(None,None,c).load()
        for key,value in [('trial_policy',None),('pick_strategy','continuous'),('calibration_trial',False)]:
            bad=copy.deepcopy(c);bad[key]=value
            with self.assertRaises(ValueError):
                DynamicPickService(None,None,bad,calibration_trial=True).load()

    def test_trial_does_not_disable_frame_or_latency_limits(self):
        c,_=enable_trial(self.config,self.report)
        c['camera_latency_seconds']=.2
        with self.assertRaisesRegex(ValueError,'LATENCY'):
            DynamicPickService(None,None,c,calibration_trial=True).load()
        c,_=enable_trial(self.config,self.report)
        c['limits']['max_frame_age']=.501
        c['limits']['max_prediction']=.9  # 单独检验图像预算，避免先触发预测范围校验。
        with self.assertRaisesRegex(ValueError,'TIME BUDGET'):
            DynamicPickService(None,None,c,calibration_trial=True).load()

    def test_trial_500ms_budget_keeps_local_inference(self):
        c,_=enable_trial(self.config,self.report)
        self.assertEqual(c['limits']['max_frame_age'],.5)
        self.assertIsNone(c['worker_url'])
        DynamicPickService(None,None,c,calibration_trial=True).load()

    def test_non_v5_request_rejected_before_camera_open(self):
        c,_=enable_trial(self.config,self.report)
        cameras,port=MagicMock(),MagicMock()
        svc=DynamicPickService(cameras,port,c,calibration_trial=True)
        svc.handle('#D,1,1,1,10,100,0,283.5,0,0,4')
        cameras.material.assert_not_called()
        self.assertIsNone(svc.session)

    def test_v5_request_initializes_trial_with_mock_camera(self):
        c,_=enable_trial(self.config,self.report)
        cameras,port=MagicMock(),MagicMock()
        svc=DynamicPickService(cameras,port,c,calibration_trial=True)
        with patch('dynamic_pick_service.LatestFrame'):
            svc.handle('#D,1,1,1,10,100,0,283.5,0,0,5')
        cameras.material.assert_called_once()
        self.assertEqual(svc.session,1)
        self.assertIsNotNone(svc.indexed)


if __name__=='__main__': unittest.main()
