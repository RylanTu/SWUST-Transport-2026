"""回转安装调试协议测试：不需要相机/IMU/准备位，不接硬件。"""
import unittest
from unittest.mock import Mock
from dual_camera_agent import Agent


class ServoInstallationTests(unittest.TestCase):
    def agent(self, replies):
        a = Agent()
        a.exchange = Mock(side_effect=replies)
        a.pose = Mock(side_effect=AssertionError('不得调用准备位或IMU查询'))
        return a

    def test_read_only_without_ready(self):
        a = self.agent(['DUAL CAM V1', 'W1500A1800'])
        p = a.motion('servo_query')
        self.assertEqual(p['yaw_deg'], 180)
        self.assertEqual([c.args[0] for c in a.exchange.call_args_list], ['Q', 'q'])

    def test_jog_one_transaction_then_readback(self):
        a = self.agent(['DUAL CAM V1', 'W1500A1800', 'DONE', 'W1502A1804'])
        p = a.motion('servo_jog', .5, True)
        self.assertEqual(p['yaw_deg'], 180.4)  # 寄存器量化，不能伪装成精确180.5°。
        self.assertEqual(a.exchange.call_args_list[2].args, ('j', 5))
        self.assertFalse(p['ready'])

    def test_bad_input_and_unconfirmed_never_move(self):
        for value, confirmed in [(5, False), (6, True), (float('nan'), True),
                                 (True, True), (.05, True), (0, True)]:
            a = self.agent(['DUAL CAM V1', 'W1500A1800'])
            with self.assertRaises(ValueError): a.motion('servo_jog', value, confirmed)
            self.assertEqual(a.exchange.call_count, 2)

    def test_range_and_old_firmware(self):
        for replies in [['DUAL CAM V1', 'W2500A3600'], ['DUAL CAM V1', 'RANGE']]:
            a = self.agent(replies)
            with self.assertRaises(ValueError): a.motion('servo_jog', 1, True)
            self.assertEqual(a.exchange.call_count, 2)

    def test_lost_readback_blocks_next_motion(self):
        a = self.agent(['DUAL CAM V1', 'W1500A1800', 'DONE', ValueError('timeout')])
        with self.assertRaises(ValueError): a.motion('servo_jog', 1, True)
        self.assertTrue(a.uncertain)
        self.assertFalse(a.serial_lock.locked())
        a.exchange = Mock(side_effect=['DUAL CAM V1', 'W1505A1809'])
        with self.assertRaises(ValueError): a.motion('servo_jog', 1, True)
        self.assertEqual(a.exchange.call_count, 2)


if __name__ == '__main__':
    unittest.main()
