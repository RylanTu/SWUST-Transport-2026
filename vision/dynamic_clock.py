"""MCU毫秒时钟映射；接收延迟未知，映射只是估计，不能代替采样时间戳。"""


class TelemetryClock:
    def __init__(self, transport_delay):
        self.delay = transport_delay
        self.last = None
        self.elapsed = 0.0
        self.origin = None

    def update(self, stamp_ms, now):
        if self.last is None:
            self.last = stamp_ms
            self.origin = now - self.delay
            return self.origin, 'anchor', self.delay
        delta = (stamp_ms - self.last) & 0xFFFFFFFF
        if delta == 0 or delta >= 0x80000000:
            raise ValueError('DYNAMIC MCU CLOCK NONMONOTONIC')
        self.last = stamp_ms
        self.elapsed += delta / 1000.0
        mapped = self.origin + self.elapsed
        lag = now - mapped
        if lag < -0.020:
            # 首包排队、随后延迟降低：只向更早的映射校正。
            # 调用者必须清除旧姿态/图像关联，本包不得用于运动。
            self.origin = now - self.delay - self.elapsed
            return now - self.delay, 'reanchor', lag
        if lag > 0.120:
            # 迟包不能通过把时间改成现在变新鲜；保持原映射，等待新包。
            return mapped, 'late', lag
        return mapped, 'ok', lag
