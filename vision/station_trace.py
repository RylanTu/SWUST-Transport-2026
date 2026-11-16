"""每次暂存定位限量异步保存证据。"""

import json
import os
import time
import uuid
from pathlib import Path
from queue import Queue, Full
from threading import Thread

import cv2


class StationTraceWriter:
    def __init__(self, folder, keep=80):
        self.folder = Path(folder)
        self.keep = keep
        self.queue = Queue(maxsize=8)
        Thread(target=self._run, daemon=True).start()

    def submit(self, images, metadata):
        if os.getenv("SWUST_AUTO_SAVE_IMAGES", "1") == "0":return False
        try:
            self.queue.put_nowait((images, metadata))
            return True
        except Full:
            print("STACK TRACE busy: request skipped", flush=True)
            return False

    def save(self, images, metadata):
        self.folder.mkdir(parents=True, exist_ok=True)
        stem = "stack-" + uuid.uuid4().hex
        paths = {}
        for name, frame in images.items():
            path = self.folder / (stem + "-" + name + ".jpg")
            if not cv2.imwrite(str(path), frame, [cv2.IMWRITE_JPEG_QUALITY, 92]):
                raise OSError("stack trace image write failed")
            paths[name] = path.name
        record = self.folder / (stem + ".json")
        record.write_text(
            json.dumps(
                dict(metadata, images=paths),
                indent=2,
                default=lambda value: value.item(),
            ),
            encoding="utf-8",
        )
        records = sorted(
            self.folder.glob("stack-*.json"),
            key=lambda path: path.stat().st_mtime_ns,
            reverse=True,
        )
        for stale in records[self.keep :]:
            for path in self.folder.glob(stale.stem + "-*.jpg"):
                path.unlink()
            stale.unlink()
        return str(record)

    def _run(self):
        while True:
            images, metadata = self.queue.get()
            try:
                print("STACK TRACE saved:", self.save(images, metadata), flush=True)
            except Exception as exc:
                print("STACK TRACE error:", exc, flush=True)
            finally:
                self.queue.task_done()


class StationTrace:
    """缓存首末画面及每帧结果，检测中不写盘；保留可能被精裁剪隐藏的外环，拷贝像素避免摄像头缓冲复用。"""

    def __init__(self, writer, precision, target):
        self.writer = writer
        self.metadata = dict(
            precision=precision, target=list(target), started_at=time.time(), frames=[]
        )
        self.images = {}
        self.session = uuid.uuid4().hex
        self.all_frames = os.getenv("SWUST_STATION_TRACE_ALL") == "1"
        self.metadata.update(session=self.session, dropped_frames=0)

    def observe(self, raw, full, crop, result, diagnostics):
        if not self.images:
            self.images["first-raw"] = raw.copy()
        self.images["last-raw"] = raw.copy()
        self.images["last-corrected"] = full.copy()
        if self.metadata["precision"] == "fine":
            self.images["last-fine"] = crop.copy()
        observation = dict(captured_at=time.time(), diagnostics=dict(diagnostics))
        if result is not None:
            observation["result"] = {
                key: result[key]
                for key in (
                    "u",
                    "v",
                    "r",
                    "kind",
                    "line_angle_deg",
                    "circles",
                    "line_circles",
                )
                if key in result
            }
        else:
            observation["result"] = None
        observation["frame_index"] = len(self.metadata["frames"]) + 1
        self.metadata["frames"].append(observation)
        if self.all_frames:
            # 保留完整采集视野；编码和写盘由后台执行，不画框污染原始像素。
            accepted = self.writer.submit(
                {"raw": raw.copy()},
                dict(session=self.session,
                     precision=self.metadata["precision"], target=self.metadata["target"],
                     **observation))
            if not accepted:
                self.metadata["dropped_frames"] += 1

    def finish(self, status, packet=None):
        self.metadata.update(status=status, packet=packet, finished_at=time.time())
        if self.images:
            self.writer.submit(self.images, self.metadata)
