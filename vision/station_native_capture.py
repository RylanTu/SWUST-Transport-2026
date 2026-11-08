"""三圆相机常驻原生JPEG；持续排空驱动缓冲，只接收本次请求之后的新帧。"""
import threading
import time
from collections import deque


class StationMJPEG:
    def __init__(self, device):
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst
        from qr_capture import configure_positioning_controls
        Gst.init(None)
        self.gst = Gst
        self.condition = threading.Condition()
        self.frames = deque(maxlen=16)
        self.count = 0
        self.error = None
        self.closed = False
        self.pipeline = Gst.parse_launch(
            'v4l2src name=camera ! image/jpeg,width=1920,height=1080,framerate=30/1 '
            '! appsink name=frames max-buffers=2 drop=false sync=false')
        self.pipeline.get_by_name('camera').set_property('device', str(device))
        self.sink = self.pipeline.get_by_name('frames')
        self.thread = None
        try:
            if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise OSError('STATION MJPEG START')
            configure_positioning_controls(device)
            self.thread = threading.Thread(target=self._receive, daemon=True)
            self.thread.start()
            deadline = time.monotonic() + 3
            with self.condition:
                while self.count < 12:
                    if self.error:
                        raise OSError(self.error)
                    remaining = deadline-time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('STATION WARMUP')
                    self.condition.wait(remaining)
        except Exception:
            self.release()
            raise

    def _receive(self):
        try:
            while not self.closed:
                sample = self.sink.emit('try-pull-sample', self.gst.SECOND)
                if sample is None:
                    raise OSError('STATION MJPEG FRAME TIMEOUT')
                buffer = sample.get_buffer()
                ok, mapped = buffer.map(self.gst.MapFlags.READ)
                if not ok:
                    raise OSError('STATION MJPEG MAP')
                try:
                    blob = bytes(mapped.data)
                finally:
                    buffer.unmap(mapped)
                pts = int(buffer.pts)
                if pts == self.gst.CLOCK_TIME_NONE:
                    raise OSError('STATION MJPEG NO TIMESTAMP')
                with self.condition:
                    self.count += 1
                    self.frames.append((pts, self.count, blob))
                    self.condition.notify_all()
        except Exception as exc:
            with self.condition:
                self.error = str(exc)
                self.condition.notify_all()

    def batch(self):
        # Gst PTS是管线时间，不是传感器曝光时刻；用它排除积压帧，不能证明曝光零延迟。
        threshold = int(self.pipeline.get_clock().get_time()-self.pipeline.get_base_time())
        deadline = time.monotonic()+1.5
        with self.condition:
            while True:
                if self.closed or self.error:
                    raise OSError(self.error or 'STATION CAMERA CLOSED')
                fresh = [frame for frame in self.frames if frame[0] >= threshold]
                if len(fresh) >= 5:
                    selected = fresh[:5]
                    if any(b[0] <= a[0] or b[1] != a[1]+1 for a,b in zip(selected, selected[1:])):
                        raise ValueError('STATION FRAME DISCONTINUITY')
                    return [row[2] for row in selected]
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('STATION FRESH BATCH TIMEOUT')
                self.condition.wait(remaining)

    def release(self):
        self.closed = True
        self.pipeline.set_state(self.gst.State.NULL)
        with self.condition:
            self.condition.notify_all()
        if self.thread is not None:
            self.thread.join(2)
