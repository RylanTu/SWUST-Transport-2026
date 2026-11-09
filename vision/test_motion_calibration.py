"""本地合成标定夹具：验证几何恢复、独立验收、失效和正式加载器兼容。
合成测量仅存在临时目录，不能部署到实车。
"""

import copy
import json
import tempfile
import unittest
from pathlib import Path
import cv2
import numpy as np
from motion_calibration import MotionCalibration, board_points, rigid, WORKING
from dynamic_pick_service import Geometry, DynamicPickService
from held_station_profile import load_held_station, held_metric_packet
from camera_bindings import STATION_CAMERA, GRIPPER_CAMERA


def fixture(folder):
    model = MotionCalibration(Path(folder) / "motion_calibration.json")
    k = np.array([[1200.0, 0, 960], [0, 1200, 540], [0, 0, 1]])
    for role, device, size in [
        ("gripper", GRIPPER_CAMERA, [1280, 960]),
        ("station", STATION_CAMERA, [1920, 1080]),
    ]:
        p = model.lenses.profile(role)
        p["lens"] = dict(matrix=k.tolist(), distortion=[0] * 5, rms=0.1)
        p["device_binding"] = dict(device=device, card="synthetic", size=size)
    model.lenses.save()
    model.configure(
        dict(
            base_radius_mm=100,
            home_grip_z_mm=200,
            yaw_zero_deg=180,
            yaw_sign=1,
            base_board=[110, -30, 100, 0],
            square_mm=10,
        )
    )
    return model, k


def hand_samples(model, k, perturb=0):
    transform = np.diag([1.0, -1.0, -1.0, 1.0])
    transform[:3, 3] = [5, 4, 120]
    g = Geometry(
        dict(
            model.data["settings"],
            camera_matrix=k,
            distortion=[0] * 5,
            tool_from_camera=transform,
        )
    )
    obj = board_points(10)
    base_board = rigid(model.data["settings"]["base_board"])
    for i, pose in enumerate(
        [
            [30, 0, 168],
            [40, 10, 174],
            [55, 25, 180],
            [70, 30, 190],
            [85, 0, 195],
            [60, 15, 185],
            [45, 30, 170],
            [80, 20, 178],
            [36, 6, 172],
            [52, 18, 182],
            [75, 10, 192],
            [66, 26, 176],
        ]
    ):
        cb = np.linalg.inv(g.camera(pose)).dot(base_board)
        rv = cv2.Rodrigues(cb[:3, :3])[0]
        uv = cv2.projectPoints(obj, rv, cb[:3, 3], k, np.zeros(5))[0].reshape(-1, 2)
        if i >= 8:
            uv[:, 0] += perturb
        model.add_hand(
            uv,
            pose,
            dict(
                model.lenses.profile("gripper")["device_binding"],
                sequence=i,
                epoch="test",
            ),
            i >= 8,
        )
    return transform


def evidence():
    return dict(
        measurement_note="仅合成测试，绝不部署实车",
        timing_samples_seconds={
            key: [value] * 5
            for key, value in dict(
                camera_latency_seconds=0.02,
                feedback_latency_seconds=0.005,
                command_latency_seconds=0.01,
                encoder_latency_seconds=0.002,
                close_seconds=0.1,
            ).items()
        },
        validated_joint_box=[[25, 190], [0, 135], [150, 220]],
        sweep_record="synthetic-only",
        sweep_clear_with_material_and_camera=True,
        maximum_tested_target_speed_mm_s=100,
        materials={
            str(i): dict(top_z_mm=110, grasp_z_mm=100, top_radius_mm=20)
            for i in range(1, 7)
        },
        capture_trials=[
            dict(
                success=True,
                condition="moving" if i % 2 else "stopped",
                record="synthetic-" + str(i),
            )
            for i in range(10)
        ],
    )


def indexed_samples(model):
    """仅临时合成夹具；三位置均人工确认的模拟记录，不部署。"""
    from indexed_pick_calibration import record
    trials = copy.deepcopy(model.data['evidence']['capture_trials'])
    for slot, (push,yaw) in enumerate(((40,160),(100,180),(50,210)),1):
        pose = dict(push_mm=push,lift_mm=100,yaw_deg=yaw)
        record(model,pose,slot,False,True,'synthetic training')
        record(model,pose,slot,True,True,'synthetic independent check')
    model.data['evidence']['capture_trials'] = trials


def held_samples(model, bad=0):
    binding = model.lenses.profile("station")["device_binding"]
    model.held_reference([320, 240], 52.9, 179.9, binding)
    j = np.array([[0.4, 1.3], [-1.1, 0.3]])
    for i, delta in enumerate(
        [[20, 0], [-20, 0], [0, 20], [0, -20], [13, 12], [-12, 9], [8, -14]]
    ):
        uv = np.array([320, 240]) + j.dot(delta)
        if i >= 4:
            uv[0] += bad
        model.add_held(uv.tolist(), delta, 52.9, -179.95, binding, i >= 4)
    return -np.linalg.inv(j)


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.model, self.k = fixture(self.temp.name)

    def test_recovers_moving_camera_rigid_transform_on_unseen_poses(self):
        expected = hand_samples(self.model, self.k)
        result = self.model.fit_hand()
        self.assertTrue(result["passed"])
        self.assertLess(result["max_mm"], 0.001)
        np.testing.assert_allclose(result["tool_from_camera"], expected, atol=0.001)

    def test_wrong_holdout_is_not_used_to_improve_fit(self):
        hand_samples(self.model, self.k, perturb=60)
        self.assertFalse(self.model.fit_hand()["passed"])
        with self.assertRaises(ValueError):
            self.model.export("dynamic")

    def test_duplicate_pose_cannot_be_validation(self):
        hand_samples(self.model, self.k)
        r = self.model.data["hand"][0]
        with self.assertRaises(ValueError):
            self.model.add_hand(r["pixels"], r["pose"], r["frame"], True)

    def test_no_measurements_cannot_export(self):
        hand_samples(self.model, self.k)
        with self.assertRaises(ValueError):
            self.model.export("dynamic")

    def test_export_passes_actual_runtime_loader_and_invalidates_after_edit(self):
        hand_samples(self.model, self.k)
        self.model.record_evidence(evidence())
        indexed_samples(self.model)
        name = self.model.export("dynamic")["file"]
        path = Path(self.temp.name) / name
        config = json.loads(path.read_text(encoding="utf8"))
        DynamicPickService(None, None, config).load()
        self.assertEqual(config['pick_strategy'], 'indexed_stop_v5')
        self.assertTrue(config['indexed_search']['validated'])
        self.assertEqual(config["limits"]["close_seconds"], 0.1)
        changed = copy.deepcopy(self.model.data["settings"])
        changed["base_radius_mm"] += 25
        self.model.configure(changed)
        self.assertFalse(path.exists())
        self.assertEqual(self.model.data["hand"], [])

    def test_exposure_jitter_exceeds_capture_budget(self):
        hand_samples(self.model, self.k)
        e = evidence()
        e["timing_samples_seconds"]["camera_latency_seconds"] = [
            0.01,
            0.02,
            0.03,
            0.04,
            0.06,
        ]
        self.model.record_evidence(e)
        with self.assertRaisesRegex(ValueError, "抖动"):
            self.model.export("dynamic")

    def test_missing_stop_capture_and_failed_trial_rejected(self):
        hand_samples(self.model, self.k)
        for change in ("moving", "failure"):
            e = evidence()
            for r in e["capture_trials"]:
                if change == "moving":
                    r["condition"] = "moving"
            if change == "failure":
                e["capture_trials"][0]["success"] = False
            self.model.record_evidence(e)
            with self.assertRaises(ValueError):
                self.model.export("dynamic")

    def test_held_cross_terms_sign_and_native_intrinsics(self):
        expected = held_samples(self.model)
        r = self.model.fit_held()
        self.assertTrue(r["passed"])
        np.testing.assert_allclose(r["mapping"], expected)
        name = self.model.export("held")["file"]
        config = load_held_station(52.9, Path(self.temp.name) / name)
        np.testing.assert_allclose(
            config["camera"]["camera_matrix"], WORKING.dot(self.k)
        )
        # 独立写出运行端的像素中心逆映射，避免测试仅重复同一导出常量。
        sx = sy = 2.25
        inverse = np.array([[sx, 0, 240+(sx-1)/2], [0, sy, (sy-1)/2], [0, 0, 1]])
        np.testing.assert_allclose(inverse.dot(config["camera"]["camera_matrix"]), self.k)
        packet = held_metric_packet(
            [321, 239], config["target"], config["camera"], False
        )
        self.assertTrue(packet.endswith("2A+0000"))

    def test_bad_held_holdout_and_heading_rejected(self):
        held_samples(self.model, bad=20)
        self.assertFalse(self.model.fit_held()["passed"])
        with self.assertRaises(ValueError):
            self.model.export("held")
        binding = self.model.lenses.profile("station")["device_binding"]
        with self.assertRaises(ValueError):
            self.model.add_held([321, 240], [10, 10], 54, 179.9, binding)

    def test_binding_change_and_nonfinite_rejected(self):
        binding = copy.deepcopy(self.model.lenses.profile("station")["device_binding"])
        binding["size"] = [3264, 2464]
        with self.assertRaises(ValueError):
            self.model.binding("station", binding)
        with self.assertRaises(ValueError):
            self.model.held_reference([float("nan"), 0], 52, 0, binding)

    def test_draft_reload_keeps_counts_but_reset_invalidates_export(self):
        held_samples(self.model)
        self.model.export("held")
        loaded = MotionCalibration(self.model.path)
        self.assertEqual(len(loaded.snapshot()["held"]), 7)
        loaded.lenses.reset("station", "lens")
        loaded.lens_changed("station")
        self.assertIsNone(loaded.data["reference"])
        self.assertEqual(loaded.snapshot()["exports"], [])


if __name__ == "__main__":
    unittest.main()
