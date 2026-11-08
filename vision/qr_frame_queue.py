"""完整扫码窗口的FIFO缓存：原生JPEG顺序落临时文件，不覆盖旧帧。

由调用者持有Condition锁。文件随一次扫码清理；磁盘错误显式上报，
不能伪装为成功采集。BGR兼容入口仍保存原对象。
"""
from collections import deque
import tempfile


class QRFrameQueue:
    maxlen = None

    def __init__(self):
        self.items = deque()
        self.file = None
        self.end = 0

    def __len__(self):
        return len(self.items)

    def append(self, item):
        stamp, frame = item
        if isinstance(frame, bytes):
            if self.file is None:
                self.file = tempfile.TemporaryFile(prefix='swust-qr-')
            self.file.seek(self.end)
            written = self.file.write(frame)
            if written != len(frame):
                raise OSError('QR spool short write')
            self.items.append((stamp, self.end, written))
            self.end += written
        else:
            self.items.append((stamp, frame))

    def popleft(self):
        item = self.items.popleft()
        if len(item) == 2:
            return item
        stamp, offset, length = item
        self.file.seek(offset)
        frame = self.file.read(length)
        if len(frame) != length:
            raise OSError('QR spool short read')
        return stamp, frame

    def clear(self):
        self.items.clear()
        if self.file is not None:
            self.file.close()
        self.file = None
        self.end = 0
