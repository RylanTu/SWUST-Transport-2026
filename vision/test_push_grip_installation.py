"""独立前推/开合事务回归，不连接串口或设备。"""
import threading
import unittest
from unittest.mock import Mock
from dual_camera_agent import Agent


class InstallationTests(unittest.TestCase):
    def agent(self, *replies):
        a = object.__new__(Agent)
        a.serial_lock = threading.Lock()
        a.uncertain = False
        a.exchange = Mock(side_effect=replies)
        return a

    def test_unknown_push_query_and_adopt(self):
        a = self.agent('DUAL CAM V1', 'PUSH UNSET', 'DONE', 'P0110')
        self.assertEqual(a.motion('push_adopt', 11, True)['push_mm'], 11)
        self.assertEqual(a.exchange.call_args_list[2].args, ('k', 11))

    def test_unknown_push_cannot_jog(self):
        a = self.agent('DUAL CAM V1', 'PUSH UNSET')
        with self.assertRaises(ValueError): a.motion('push_jog', 1, True)
        self.assertEqual(a.exchange.call_count, 2)

    def test_push_quick_steps_and_endpoint_rejection(self):
        for step in (-20, -10, -5, -1, 1, 5, 10, 20):
            a = self.agent('DUAL CAM V1', 'P1000', 'DONE', f'P{int((100+step)*10):04d}')
            self.assertEqual(a.motion('push_jog', step, True)['push_mm'], 100+step)
            self.assertEqual(a.exchange.call_args_list[2].args, ('g', step*10))
        for step, raw in [(20.1,'P1000'),(-20.1,'P1000'),(20,'P9900'),(-20,'P0100')]:
            a = self.agent('DUAL CAM V1', raw)
            with self.assertRaises(ValueError): a.motion('push_jog', step, True)
            self.assertEqual(a.exchange.call_count, 2)

    def test_separate_channels_and_quantized_pwm(self):
        for action, raw, after, opcode in [('push_jog', 'P0110', 'P0120', 'g'),
                                           ('grip_jog', 'W0751A0339', 'W0758A0348', 'v')]:
            a = self.agent('DUAL CAM V1', raw, 'DONE', after)
            a.motion(action, 1, True)
            self.assertEqual(a.exchange.call_args_list[2].args, (opcode, 10))

    def test_bad_input_old_firmware_and_bounds(self):
        for action, value, raw in [('push_adopt', 190.1, 'PUSH UNSET'),
                                   ('push_jog', 1, 'P9999'), ('grip_jog', 1, 'W2500A2700'),
                                   ('grip_jog', float('nan'), 'W0751A0339'),
                                   ('grip_jog', 6, 'W0751A0339'), ('push_jog', 1, 'RANGE')]:
            a = self.agent('DUAL CAM V1', raw)
            with self.assertRaises(ValueError): a.motion(action, value, True)
            self.assertEqual(a.exchange.call_count, 2)

    def test_exploration_crosses_old_190_limit(self):
        a=self.agent('DUAL CAM V1','P1900','DONE','P2100')
        self.assertEqual(a.motion('push_jog',20,True)['push_mm'],210)
        self.assertEqual(a.exchange.call_args_list[2].args,('g',200))

    def test_failure_no_retry_and_mismatch_uncertain(self):
        for reply in ['TIMEOUT', 'RANGE']:
            a = self.agent('DUAL CAM V1', 'P0110', reply)
            with self.assertRaises(ValueError): a.motion('push_jog', 1, True)
            self.assertEqual(a.uncertain, reply != 'RANGE')
            self.assertEqual(a.exchange.call_count, 3)
        a = self.agent('DUAL CAM V1', 'P0110', 'DONE', 'P0140')
        with self.assertRaises(ValueError): a.motion('push_jog', 1, True)
        self.assertTrue(a.uncertain)

    def test_confirmation_and_busy(self):
        a = self.agent('DUAL CAM V1', 'W0751A0339')
        with self.assertRaises(ValueError): a.motion('grip_jog', 1, False)
        self.assertEqual(a.exchange.call_count, 2)
        a.serial_lock.acquire()
        with self.assertRaises(ValueError): a.motion('grip_query')
        self.assertEqual(a.exchange.call_count, 2)

    def test_yaw_presets_use_single_id_command(self):
        for slot, angle in [(1, 731), (2, 1552), (3, 2835)]:
            a = self.agent('DUAL CAM V1', 'W1362A1552', 'DONE', f'W1362A{angle:04d}')
            self.assertEqual(a.motion('servo_preset', slot, True)['yaw_deg'], angle/10)
            self.assertEqual(a.exchange.call_args_list[2].args, ('w', slot))
        a = self.agent('DUAL CAM V1', 'W1362A1552', 'YAW LOCKED')
        with self.assertRaises(ValueError): a.motion('servo_preset', 1, True)
        self.assertFalse(a.uncertain)
        a = self.agent('DUAL CAM V1', 'W1362A1552', 'TIMEOUT')
        with self.assertRaises(ValueError): a.motion('servo_preset', 1, True)
        self.assertTrue(a.uncertain)


if __name__ == '__main__': unittest.main()
