"""电脑试抓输入留档：有界后台队列，保留原始JPEG，不重编码、不删除旧批次。"""
import json
import queue
import threading
import time
import uuid
from pathlib import Path
from archive_storage import ArchiveSpaceGuard


class PcPickArchive:
    def __init__(self, root, capacity=64):
        self.root = Path(root) / (time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8])
        self.space = ArchiveSpaceGuard(self.root)
        self.pending = queue.Queue(maxsize=capacity)
        self.dropped = self.errors = self.saved = 0
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()
        print('PC_PICK_ARCHIVE '+str(self.root), flush=True)

    def submit(self, jpeg, metadata):
        # 每次请求独立编号，兼容多请求并发与相同请求ID。
        record = dict(metadata, received_unix=time.time())
        try:
            self.pending.put_nowait((uuid.uuid4().hex, jpeg, record))
        except queue.Full:
            with self.lock:
                self.dropped += 1
            print('PC_PICK_ARCHIVE_DROP count=%d' % self.dropped, flush=True)

    def _run(self):
        while True:
            name, jpeg, record = self.pending.get()
            try:
                if not self.space.check(len(jpeg)+65536):
                    continue
                self.root.mkdir(parents=True, exist_ok=True)
                (self.root/(name+'.jpg')).write_bytes(jpeg)
                pending = self.root/(name+'.pending')
                pending.write_text(json.dumps(record, ensure_ascii=False), encoding='utf8')
                pending.replace(self.root/(name+'.json'))
                self.saved += 1
            except (OSError, ValueError, TypeError) as exc:
                self.space.on_error(exc)
                self.errors += 1
                print('PC_PICK_ARCHIVE_ERROR '+str(exc), flush=True)
            finally:
                self.pending.task_done()
