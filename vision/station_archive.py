"""三圆后台留档：队列满时丢留档，不阻塞识别；result.json最后发布。"""
import json
import os
import queue
import threading
from pathlib import Path
from archive_storage import ArchiveSpaceGuard

class StationArchive:
    def __init__(self, root, capacity=4, keep=400):
        self.root=Path(root)
        self.space=ArchiveSpaceGuard(self.root)
        self.keep=keep
        self.queue=queue.Queue(maxsize=capacity)
        self.dropped=0
        self.errors=0
        self.thread=threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def submit(self, name, blobs, result):
        if os.getenv("SWUST_AUTO_SAVE_IMAGES", "1") == "0":return False
        try:
            self.queue.put_nowait((name, tuple(blobs), dict(result)))
            return True
        except queue.Full:
            self.dropped+=1
            print('STATION_ARCHIVE_DROP count=%d'%self.dropped, flush=True)
            return False

    def _write(self, name, blobs, result):
        if not self.space.check(sum(len(blob) for blob in blobs)+65536):return
        folder=self.root/name
        folder.mkdir(parents=True)
        for i, blob in enumerate(blobs):
            (folder/('frame-%d.jpg'%i)).write_bytes(blob)
        pending=folder/'result.pending'
        pending.write_text(json.dumps(result,indent=2),encoding='utf8')
        pending.replace(folder/'result.json')
        folders=sorted(p for p in self.root.iterdir() if p.is_dir() and (p/'result.json').exists())
        for old in folders[:-self.keep]:
            for filename in ['result.json']+['frame-%d.jpg'%i for i in range(5)]:
                (old/filename).unlink(missing_ok=True)
            try:old.rmdir()
            except OSError:pass

    def _run(self):
        while True:
            item=self.queue.get()
            try:
                if item is None:return
                self._write(*item)
            except (OSError,ValueError,TypeError) as exc:
                self.space.on_error(exc)
                self.errors+=1
                print('STATION_ARCHIVE_ERROR %s'%exc,flush=True)
            finally:self.queue.task_done()

    def close(self):
        # 仅用于正常退出；运行时submit永不等待磁盘。
        self.queue.put(None)
        self.thread.join()
