"""上位机采样契约：不隐式运动，照片/姿态/标定版本一致，拒绝重复帧。"""

import copy
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
import motion_calibration_panel as adapter
from test_motion_calibration import fixture


class PanelTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        model, _ = fixture(self.temp.name)
        self.pose = dict(
            ready=True,
            uncertain=False,
            imu_yaw_deg=0,
            push_mm=50,
            lift_mm=20,
            yaw_deg=180,
        )
        self.panel = SimpleNamespace(
            advanced=model,
            advanced_frozen=None,
            advanced_image=None,
            motion=Mock(return_value=self.pose),
        )

    def freeze(self):
        meta = copy.deepcopy(
            self.panel.advanced.lenses.profile("gripper")["device_binding"]
        )
        image = np.zeros((1080, 1920, 3), np.uint8)
        points = np.mgrid[:9, :6].T.reshape(-1, 2).astype(float) * 10 + 200
        with patch.object(adapter, "frame", return_value=(image, meta)), patch.object(
            adapter, "corners", return_value=points
        ):
            return adapter.execute(self.panel, "hand_freeze", {})

    def test_freeze_queries_only_and_saves_matching_pose(self):
        result = self.freeze()
        self.assertEqual(self.panel.motion.call_count, 2)
        self.panel.motion.assert_called_with("query", 0, False)
        adapter.execute(
            self.panel,
            "hand_capture",
            dict(frame_id=result["frame_id"], origin_confirmed=True),
        )
        self.assertEqual(self.panel.advanced.data["hand"][0]["pose"], [50, 20, 180])
        self.assertIsNone(self.panel.advanced_frozen)

    def test_origin_confirmation_and_new_geometry_invalidate_frozen_frame(self):
        result = self.freeze()
        with self.assertRaises(ValueError):
            adapter.execute(
                self.panel, "hand_capture", dict(frame_id=result["frame_id"])
            )
        settings = copy.deepcopy(self.panel.advanced.data["settings"])
        settings["base_radius_mm"] += 1
        adapter.execute(self.panel, "configure", dict(settings=settings))
        with self.assertRaisesRegex(ValueError, "失效"):
            adapter.execute(
                self.panel,
                "hand_capture",
                dict(frame_id=result["frame_id"], origin_confirmed=True),
            )

    def test_movement_during_freeze_rejected(self):
        self.panel.motion.side_effect = [self.pose, dict(self.pose, lift_mm=21)]
        with self.assertRaisesRegex(ValueError, "姿态改变"):
            self.freeze()
        self.assertIsNone(self.panel.advanced_frozen)

    def test_held_needs_five_distinct_frames(self):
        meta = dict(
            self.panel.advanced.lenses.profile("station")["device_binding"],
            epoch="a",
            sequence=1,
        )
        with patch.object(
            adapter, "frame", return_value=(np.zeros((2, 2, 3), np.uint8), meta)
        ), patch.object(
            adapter.cv2, "undistort", side_effect=lambda im, *args: im
        ), patch.object(
            adapter,
            "find_station_center",
            return_value=dict(u=320, v=240, circles=[1, 2, 3]),
        ):
            with self.assertRaisesRegex(ValueError, "重复帧"):
                adapter.execute(self.panel, "held_reference", {})
        self.assertIsNone(self.panel.advanced.data["reference"])

    def test_held_stable_sequence_queries_without_motion(self):
        meta = self.panel.advanced.lenses.profile("station")["device_binding"]
        frames = [
            (np.zeros((2, 2, 3), np.uint8), dict(meta, epoch="a", sequence=i))
            for i in range(5)
        ]
        with patch.object(adapter, "frame", side_effect=frames), patch.object(
            adapter.cv2, "undistort", side_effect=lambda im, *args: im
        ), patch.object(
            adapter,
            "find_station_center",
            return_value=dict(u=320, v=240, circles=[1, 2, 3]),
        ):
            adapter.execute(self.panel, "held_reference", {})
        self.assertEqual(self.panel.advanced.data["reference"]["center"], [320, 240])
        self.assertTrue(
            all(c.args == ("query", 0, False) for c in self.panel.motion.call_args_list)
        )


    def test_station_without_arm_baseline_queries_pwm_only(self):
        self.panel.motion.side_effect = [
            dict(ready=False, uncertain=False, imu_yaw_deg=0.3),
            dict(uncertain=False, yaw_deg=155.2),
        ]
        pose = adapter.station_pose(self.panel)
        self.assertEqual(pose["yaw_deg"], 155.2)
        self.assertEqual([c.args for c in self.panel.motion.call_args_list],
                         [("query", 0, False), ("servo_query", 0, False)])

    def test_station_rejects_unknown_and_missing_imu(self):
        for pose in [dict(uncertain=True, imu_yaw_deg=0),
                     dict(uncertain=False), dict(uncertain=False, imu_yaw_deg=float('nan'))]:
            self.panel.motion.return_value = pose
            with self.assertRaises(ValueError):
                adapter.station_pose(self.panel)

    def test_imu_override_keeps_raw_reading_and_arm_guard(self):
        m = self.panel.advanced
        meta = m.lenses.profile("station")["device_binding"]
        m.held_reference([320,240],155.2,0.3,meta)
        with self.assertRaises(ValueError):
            m.add_held([340,240],[0,-40],155.2,2.5,meta)
        m.add_held([340,240],[0,-40],155.2,2.5,meta,override_imu=True)
        self.assertEqual(m.data["held"][-1]["imu_yaw_deg"],2.5)
        self.assertTrue(m.data["held"][-1]["imu_check_overridden"])
        with self.assertRaises(ValueError):
            m.add_held([340,240],[0,40],160,2.5,meta,override_imu=True)

    def test_hand_still_requires_baseline(self):
        self.panel.motion.return_value = dict(self.pose, ready=False)
        with self.assertRaises(ValueError):
            adapter.stable_pose(self.panel)


if __name__ == "__main__":
    unittest.main()
