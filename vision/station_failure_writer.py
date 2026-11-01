"""限量后台保存失败证据，不阻塞下一视觉请求。"""

from queue import Queue, Full
from threading import Thread


class StationFailureWriter:
    def __init__(self, save):
        self.save = save
        self.queue = Queue(maxsize=2)
        Thread(target=self._run, daemon=True).start()

    def submit(self, frame, metadata, folder):
        try:
            self.queue.put_nowait(
                (None if frame is None else frame.copy(), dict(metadata), folder)
            )
            return True
        except Full:
            print("STATION archive busy: skipped image", flush=True)
            return False

    def _run(self):
        while True:
            frame, metadata, folder = self.queue.get()
            try:
                print(
                    "STATION failure image:",
                    self.save(frame, metadata, folder),
                    flush=True,
                )
            except Exception as exc:
                print("STATION failure archive error:", exc, flush=True)
            finally:
                self.queue.task_done()
