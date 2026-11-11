import unittest
from dynamic_clock import TelemetryClock

class ClockTests(unittest.TestCase):
    def test_old_fixed_anchor_reproduces_false_future(self):
        # 第一包比随后包多排队80ms，旧逻辑在下一包报错。
        origin=10.080-.010
        self.assertLess(10.120-(origin+.120),-.020)
        clock=TelemetryClock(.010)
        clock.update(1000,10.080)
        _,state,lag=clock.update(1120,10.120)
        self.assertEqual(state,'reanchor')
        self.assertLess(lag,-.020)
        self.assertEqual(clock.update(1163,10.163)[1],'ok')

    def test_delay_does_not_become_fresh_by_reanchoring(self):
        clock=TelemetryClock(.010);clock.update(1000,10)
        self.assertEqual(clock.update(1040,10.250)[1],'late')
        self.assertEqual(clock.update(1280,10.280)[1],'ok')

    def test_wrap_duplicate_and_backward(self):
        clock=TelemetryClock(.010);clock.update(0xfffffff0,10)
        self.assertEqual(clock.update(24,10.040)[1],'ok')
        for value in (24,20):
            with self.assertRaises(ValueError): clock.update(value,10.05)

    def test_normal_jitter(self):
        clock=TelemetryClock(.010);clock.update(0,10)
        for n in range(1,200):
            self.assertEqual(clock.update(n*40,10+n*.040+(n%4)*.003)[1],'ok')
