"""按曝光时间插值随动相机姿态。所有时间已换算到同一个单调时钟。

这里不负责时钟同步，不允许把接收时刻冒充曝光时刻。回转角是PWM模型估计，
明确保留来源；升降、前推应来自编码器反馈。无前后包围样本时不外推。
"""
from collections import deque
import math


class ArmPoseHistory:
    # 显式固定轴顺序，兼容Jetson的旧Python，不依赖字典遍历顺序。
    AXES = ('push_mm', 'lift_mm', 'yaw_deg')

    def __init__(self, max_gap_seconds, capacity=256):
        if not math.isfinite(max_gap_seconds) or max_gap_seconds <= 0 or capacity < 2:
            raise ValueError('姿态历史参数无效')
        self.max_gap = max_gap_seconds
        self.samples = deque(maxlen=capacity)
        self.axes = {name: deque(maxlen=capacity) for name in self.AXES}

    def append_axis(self, name, stamp, value):
        """各轴按各自的接收时间减标定延迟入队，旧缓存不能用新时间重复发布。"""
        if not all(math.isfinite(v) for v in (stamp, value)):
            raise ValueError('姿态值非有限数')
        rows = self.axes[name]
        if rows and stamp <= rows[-1][0]:
            return False
        rows.append((stamp, value))
        return True

    def latest_common_time(self):
        if any(not rows for rows in self.axes.values()):
            raise ValueError('三轴反馈不完整')
        return min(rows[-1][0] for rows in self.axes.values())

    def append(self, stamp, push_mm, lift_mm, yaw_deg):
        sample = (stamp, push_mm, lift_mm, yaw_deg)
        if not all(math.isfinite(x) for x in sample):
            raise ValueError('姿态值非有限数')
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        self.samples.append(sample)
        for name, value in zip(self.AXES, sample[1:]):
            self.append_axis(name, stamp, value)
        return True

    def at(self, exposure_stamp):
        if not math.isfinite(exposure_stamp):
            raise ValueError('曝光时间无效')
        return self._pose([self._at_axis(self.axes[name], exposure_stamp) for name in self.AXES])

    def _at_axis(self, rows, exposure_stamp):
        for row in rows:
            if exposure_stamp == row[0]:
                return row[1]
        for before, after in zip(rows, list(rows)[1:]):
            if before[0] < exposure_stamp < after[0]:
                gap = after[0] - before[0]
                if gap > self.max_gap:
                    raise ValueError('曝光期间姿态反馈存在缺口')
                ratio = (exposure_stamp - before[0]) / gap
                # PWM机构角为有限行程绝对角，不能自动按360度最短路径绕回。
                return before[1] + (after[1]-before[1])*ratio
        raise ValueError('缺少包围曝光时刻的姿态，禁止使用当前姿态代替')

    @staticmethod
    def _pose(values):
        return dict(push_mm=values[0], lift_mm=values[1], yaw_deg=values[2],
                    yaw_source='pwm_estimated')
