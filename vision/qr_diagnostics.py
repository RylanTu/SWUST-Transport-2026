"""限量保存扫码证据，磁盘写入不在采集或解码线程执行。"""

import json
import os
from pathlib import Path
import queue
import threading
import time
import uuid


class QRFrameRecorder:
    def __init__(self, folder=None, interval=0.25, limit=24, clock=time.monotonic):
        self.enabled = os.getenv("SWUST_QR_DIAGNOSTICS", "1") == "1"
        self.folder = Path(
            folder
            or os.getenv(
                "SWUST_QR_DIAGNOSTIC_DIR",
                str(Path(__file__).parent / "recognition_runs" / "qr_debug"),
            )
        )
        self.folder /= time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
        self.interval, self.limit, self.clock = interval, limit, clock
        self.start = self.clock()
        self.next_sample = self.start
        self.accepted = self.written = self.dropped = 0
        self.pending = queue.Queue(maxsize=4)
        self.done = threading.Event()
        self.worker = None

    def submit(self, raw, decoded_input):
        if not self.enabled or self.accepted >= self.limit or self.done.is_set():
            return
        now = self.clock()
        # 只记录接近扫码窗口，不能在长时间等待时无限采图。
        if now < self.next_sample or now - self.start > self.interval * self.limit:
            return
        self.next_sample = now + self.interval
        try:
            self.pending.put_nowait(
                (self.accepted + 1, now - self.start, raw, decoded_input)
            )
        except queue.Full:
            self.dropped += 1
            return
        self.accepted += 1
        if self.worker is None:
            self.worker = threading.Thread(target=self._write, daemon=True)
            self.worker.start()

    def _write(self):
        try:
            import cv2

            self.folder.mkdir(parents=True, exist_ok=True)
            print(
                "QR_DEBUG folder=%s interval=%.2fs limit=%d"
                % (self.folder, self.interval, self.limit),
                flush=True,
            )
            while not self.done.is_set() or not self.pending.empty():
                try:
                    index, elapsed, raw, decoded_input = self.pending.get(timeout=0.1)
                except queue.Empty:
                    continue
                stem = "%03d-%.3fs" % (index, elapsed)
                # 证据解码在写盘线程执行，不阻塞采集。
                from qr_mjpeg import decode_jpeg
                if isinstance(raw, bytes):
                    (self.folder / (stem + "-camera.jpg")).write_bytes(raw)
                    raw = decode_jpeg(raw)
                if isinstance(decoded_input, bytes):
                    decoded_input = decode_jpeg(decoded_input)
                raw_ok = cv2.imwrite(
                    str(self.folder / (stem + "-raw.jpg")),
                    raw,
                    [cv2.IMWRITE_JPEG_QUALITY, 95],
                )
                input_ok = cv2.imwrite(
                    str(self.folder / (stem + "-decode.jpg")),
                    decoded_input,
                    [cv2.IMWRITE_JPEG_QUALITY, 95],
                )
                if not raw_ok or not input_ok:
                    raise OSError("QR evidence image write failed")
                metadata = dict(
                    elapsed_s=elapsed,
                    raw_shape=list(raw.shape),
                    input_shape=list(decoded_input.shape),
                )
                (self.folder / (stem + ".json")).write_text(
                    json.dumps(metadata), encoding="utf-8"
                )
                self.written += 1
        except Exception as exc:
            # 诊断失败不能使有效扫码失败。
            self.enabled = False
            print("QR_DEBUG error=%s" % exc, flush=True)

    def close(self):
        self.done.set()
        if self.worker is not None:
            self.worker.join(timeout=0.2)
