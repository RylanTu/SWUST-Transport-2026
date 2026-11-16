"""抓取关键帧留档。串口发出控制指令后提交，编码和落盘由后台完成。"""
import json
from pathlib import Path
import queue
import threading
import time
import shutil

import cv2
from archive_storage import ArchiveSpaceGuard


class RawPickArchive:
    def __init__(self, root, keep=240, max_bytes=256*1024*1024, interval=.2):
        self.root = Path(root)
        self.space = ArchiveSpaceGuard(self.root)
        self.keep = keep
        self.max_bytes=max_bytes
        self.interval=interval
        self.last_submit=float('-inf')
        self.last_event=None
        self.saved=self.dropped=0
        self.write_ms=0.
        self.last_id = 0
        self.pending = queue.Queue(maxsize=3)
        self.dataset = None
        self.dataset_check = 0.
        threading.Thread(target=self._run, daemon=True).start()

    def submit(self, frame, data):
        now=time.monotonic()
        event=(data.get('session'),data.get('action'),data.get('phase'))
        critical=data.get('action') in (2,4,5) and event!=self.last_event
        if now-self.last_submit<self.interval and not critical:
            self.dropped+=1
            return
        try:
            self.pending.put_nowait((frame, data))
            self.last_submit=now;self.last_event=event
        except queue.Full:
            self.dropped+=1  # 保留控制节拍，磁盘慢时跳过留档。

    def prune(self, required):
        """只覆盖本目录数字命名的运行帧，绝不递归清理采集/手动照片。"""
        if not self.root.exists():return
        rows=[]
        for path in self.root.glob('*.jpg'):
            if path.stem.isdigit() and not path.is_symlink() and path.is_file():
                meta=path.with_suffix('.json')
                size=path.stat().st_size+(meta.stat().st_size if meta.is_file() and not meta.is_symlink() else 0)
                rows.append((path,size))
        rows.sort(key=lambda row:int(row[0].stem))
        total=sum(size for _,size in rows)
        free=shutil.disk_usage(str(self.root)).free
        while rows and (len(rows)>=self.keep or total+required>self.max_bytes or free<self.space.reserve+required):
            path,size=rows.pop(0)
            for old in (path,path.with_suffix('.json')):
                if not old.is_symlink():
                    try:old.unlink()
                    except FileNotFoundError:pass
            total-=size
            free=shutil.disk_usage(str(self.root)).free

    def _write(self, frame, data):
        started=time.perf_counter()
        self.prune(frame.nbytes*2+65536)
        if not self.space.check(frame.nbytes*2+65536):
            return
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
        if time.monotonic() >= self.dataset_check:
            self.dataset_check = time.monotonic() + 1.
            flag = Path("/home/rylantu/vision/material-dataset-active.json")
            self.dataset = None
            if flag.exists():
                value = json.loads(flag.read_text(encoding="utf8"))
                batch = value.get("batch", "")
                if batch and all(c.isalnum() or c == "-" for c in batch):
                    self.dataset = flag.parent / "material-datasets" / batch
        if self.dataset is not None:
            if not self.space.check(len(image)*2+65536, path=self.dataset):
                return
            self.dataset.mkdir(parents=True, exist_ok=True)
            (self.dataset / (name+'.jpg')).write_bytes(image.tobytes())
            (self.dataset / (name+'.json')).write_text(payload, encoding='utf8')
        pending = self.root / 'latest.pending'
        pending.write_text(payload, encoding='utf8')
        pending.replace(self.root / 'latest.json')
        self.saved+=1
        self.write_ms=(time.perf_counter()-started)*1000

    def _run(self):
        while True:
            item = self.pending.get()
            try:
                self._write(*item)
            except (OSError, ValueError, cv2.error) as exc:
                self.space.on_error(exc)
                print('RAW_PICK_ARCHIVE_ERROR', exc, flush=True)
            finally:
                self.pending.task_done()
