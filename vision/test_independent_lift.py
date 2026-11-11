"""独立升降离线回归：不打开串口，不把未知前推伪装成已知坐标。"""
import threading
import unittest
from unittest.mock import Mock
from dual_camera_agent import Agent
from gripper_local_calibration import local_pose, empty_group


class LiftTests(unittest.TestCase):
    def test_only_unsampled_group_can_replace_base(self):
        group = dict(points=[], center_uv=None, samples=[], report=None, joint_report=None)
        self.assertTrue(empty_group(group))
        for key, value in [('points', [{'uv': [1, 2]}]), ('center_uv', [0, 0]),
                           ('samples', [{'pose': [1, 2, 3]}]),
                           ('report', {'passed': False}), ('joint_report', {'passed': True})]:
            self.assertFalse(empty_group(dict(group, **{key: value})), key)

    def make(self, replies):
        agent = object.__new__(Agent)
        agent.serial_lock = threading.Lock()
        agent.uncertain = False
        agent.exchange = Mock(side_effect=replies)
        return agent

    def test_home_does_not_move_or_initialize_push(self):
        a = self.make(['DUAL CAM V1', 'LIFT UNSET', 'DONE', 'L000'])
        result = a.motion('lift_home', 0, True)
        self.assertFalse(result['ready'])
        self.assertTrue(result['lift_ready'])
        self.assertEqual([c.args[:2] for c in a.exchange.call_args_list],
                         [('Q', 0), ('e', 0), ('e', 1), ('e', 0)])

    def test_absolute_step_and_limits(self):
        a = self.make(['DUAL CAM V1', 'L120', 'DONE', 'L130'])
        self.assertEqual(a.motion('lift_only', 130, True)['lift_mm'], 130)
        self.assertEqual(a.exchange.call_args_list[2].args, ('l', 130))
        for current, target in [('L000', 130), ('L130', 145), ('LIFT UNSET', 10)]:
            a = self.make(['DUAL CAM V1', current])
            with self.assertRaises(ValueError): a.motion('lift_only', target, True)
            self.assertEqual(a.exchange.call_count, 2)

    def test_old_firmware_and_unknown_action_not_retried(self):
        a = self.make(['DUAL CAM V1', 'RANGE'])
        with self.assertRaisesRegex(ValueError, '重新编译'): a.motion('lift_home', 0, True)
        a = self.make(['DUAL CAM V1', 'L000', 'TIMEOUT'])
        with self.assertRaises(ValueError): a.motion('lift_only', 10, True)
        self.assertTrue(a.uncertain)
        self.assertEqual(a.exchange.call_count, 3)

    def test_manual_mapping_keeps_unknown_push(self):
        panel = Mock()
        panel.motion.side_effect = [dict(ready=False, uncertain=False),
                                   dict(lift_ready=True, lift_mm=130, uncertain=False),
                                   dict(yaw_deg=283.5, uncertain=False),
                                   dict(push_ready=False, push_mm=None, uncertain=False)]
        self.assertEqual(local_pose(panel), dict(push_mm=None, lift_mm=130, yaw_deg=283.5))

    def test_independent_push_baseline_used_for_new_samples(self):
        panel = Mock()
        panel.motion.side_effect = [dict(ready=False, uncertain=False),
                                   dict(lift_ready=True, lift_mm=50, uncertain=False),
                                   dict(yaw_deg=155.2, uncertain=False),
                                   dict(push_ready=True, push_mm=115, uncertain=False)]
        self.assertEqual(local_pose(panel), dict(push_mm=115, lift_mm=50, yaw_deg=155.2))


if __name__ == '__main__': unittest.main()
