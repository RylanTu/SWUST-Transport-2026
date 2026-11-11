"""抓取关键帧留档。串口发出控制指令后提交，编码和落盘由后台完成。"""
import json
from pathlib import Path
import queue
import threading
import time

import cv2


class RawPickArchive:
    def __init__(self, root, keep=240):
        self.root = Path(root)
        self.keep = keep
        self.last_id = 0
        self.pending = queue.Queue(maxsize=3)
        threading.Thread(target=self._run, daemon=True).start()

    def submit(self, frame, data):
        try:
            self.pending.put_nowait((frame, data))
        except queue.Full:
            pass  # 保留当前控制节拍，磁盘慢时跳过留档。

    def _write(self, frame, data):
        self.root.mkdir(parents=True, exist_ok=True)
        # Jetson 使用 Python 3.6，没有 time_ns 和 Path.unlink(missing_ok=...)。
        self.last_id = max(self.last_id+1,int(time.time()*1_000_000))
        name = str(self.last_id)
        ok, image = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 91])
        if not ok:
            return
        (self.root / (name+'.jpg')).write_bytes(image.tobytes())
        record = dict(data, frame=name)
        payload = json.dumps(record, ensure_ascii=False)
        (self.root / (name+'.json')).write_text(payload, encoding='utf8')
        pending = self.root / 'latest.pending'
        pending.write_text(payload, encoding='utf8')
        pending.replace(self.root / 'latest.json')
        for old in sorted(self.root.glob('[0-9]*.jpg'))[:-self.keep]:
            for path in (old,old.with_suffix('.json')):
                try:
                    path.unlink()
                except FileNotFoundError:
                    pass

    def _run(self):
        while True:
            item = self.pending.get()
            try:
                self._write(*item)
            except (OSError, ValueError, cv2.error) as exc:
                print('RAW_PICK_ARCHIVE_ERROR', exc, flush=True)
            finally:
                self.pending.task_done()
