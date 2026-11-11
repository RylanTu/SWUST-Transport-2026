from camera_bindings import STATION_CAMERA, QR_CAMERA, GRIPPER_CAMERA

"""扫码采集与解码并行，首个有效任务即确认，无需停车。"""
import os
import time
import threading
from collections import deque
from pathlib import Path
import cv2
from qr_capture import configure_qr_exposure
from qr_diagnostics import QRFrameRecorder
from recognition import (
    RecognitionError,
    open_camera,
    crop_roi,
    task_valid,
    read_moving_task_qr,
    archive_result,
)


def task_scan_frame(frame):
    """兼容BGR入口的解码缩放；原生JPEG不经此函数、不重编码。"""
    height, width = frame.shape[:2]
    scale = min(1.0, 960.0 / width, 540.0 / height)
    if scale < 1.0:
        return cv2.resize(
            frame,
            (round(width * scale), round(height * scale)),
            interpolation=cv2.INTER_AREA,
        )
    return frame


class MovingTaskScanner:
    """车辆运动期间接受首个有效任务码。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.ready = threading.Condition()
        from qr_frame_queue import QRFrameQueue
        self.frames = QRFrameQueue()
        self.captured = self.decoded = self.dropped = 0
        self.selected = 0
        self.latest_age_ms = []
        self.capture_thread = None
        self.decode_thread = None
        self.capture_done = False
        self.stop = threading.Event()
        self.cancelled = False
        self.value = None
        self.compute_source = None
        self.error = None

    def running(self):
        return (self.capture_thread is not None and self.capture_thread.is_alive()) or (
            self.decode_thread is not None and self.decode_thread.is_alive()
        )

    def snapshot(self):
        with self.lock:
            return self.value, self.error

    def result_source(self, value):
        with self.lock:
            return self.compute_source if value is not None and value == self.value else None

    def start(self, capture=None):
        if self.running():
            return False
        with self.lock:
            self.value = None
            self.compute_source = None
            self.error = None
            self.cancelled = False
        with self.ready:
            self.frames.clear()
            self.captured = self.decoded = self.dropped = 0
            self.capture_done = False
            self.selected = 0
            self.latest_age_ms = []
        self.stop.clear()
        self.decode_thread = threading.Thread(target=self._decode, daemon=True)
        self.capture_thread = threading.Thread(
            target=self._capture, args=(capture,), daemon=True
        )
        self.decode_thread.start()
        self.capture_thread.start()
        return True

    def _capture(self, capture):
        recorder = QRFrameRecorder()
        try:
            roi_text = os.getenv("SWUST_RECOGNITION_ROI", "")
            roi = tuple(int(v) for v in roi_text.split(",")) if roi_text else None
            if roi is not None and len(roi) != 4:
                raise RecognitionError("ROI ERROR")
            if capture is None:
                camera = os.getenv("SWUST_RECOGNITION_CAMERA", QR_CAMERA)
                try:
                    configure_qr_exposure(int(camera) if camera.isdigit() else camera)
                except (OSError, ValueError) as exc:
                    raise RecognitionError("QR EXPOSURE") from exc
                from qr_mjpeg import open_task_camera
                capture = open_task_camera(int(camera) if camera.isdigit() else camera)
            if not capture.isOpened():
                raise RecognitionError("CAMERA ERROR")
            while not self.stop.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    if self.stop.is_set():
                        break
                    raise RecognitionError("FRAME ERROR")
                raw_frame = frame
                if isinstance(frame, bytes):
                    # 仅显式ROI需要本地解码；常规路径保留原始JPEG。
                    if roi is not None:
                        from qr_mjpeg import decode_jpeg
                        frame = task_scan_frame(crop_roi(decode_jpeg(frame), roi))
                else:
                    frame = task_scan_frame(crop_roi(frame, roi))
                recorder.submit(raw_frame, frame)
                # 任务板离开画面后仍解码已采窗口；找到有效任务码即结束；此前逐帧处理，不覆盖积压帧。

                with self.ready:
                    if self.stop.is_set():
                        break
                    self.captured += 1
                    self.frames.append((time.monotonic(), frame))
                    self.ready.notify()
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            with self.lock:
                self.error = (
                    str(exc) if isinstance(exc, RecognitionError) else "QR CAMERA"
                )
            print("QR capture error:", exc, flush=True)
        finally:
            recorder.close()
            if capture is not None:
                capture.release()
            with self.ready:
                self.capture_done = True
                self.ready.notify_all()

    def _decode(self):
        # 两条独立HTTP连接覆盖上传/计算等待；不共享HTTPConnection。
        # 本机模式保留单线程，避免Jetson CPU抢占采集。
        count = 2 if os.getenv('SWUST_QR_WORKER_URL', '') else 1
        workers = [threading.Thread(target=self._decode_worker, daemon=True)
                   for _ in range(count)]
        for worker in workers:
            worker.start()
        for worker in workers:
            worker.join()
        self.stop.set()
        with self.ready:
            self.frames.clear()

    def _next_frame(self):
        # 完整FIFO，不跳帧；两条连接取不同条目，结果可异步返回。
        stamp, frame = self.frames.popleft()
        self.latest_age_ms.append((time.monotonic() - stamp) * 1000)
        del self.latest_age_ms[:-512]
        return frame

    def _decode_worker(self):
        remote = None
        try:
            decoder = read_moving_task_qr
            endpoint = os.getenv('SWUST_QR_WORKER_URL', '')
            if endpoint:
                from urllib.parse import urlparse
                from qr_remote import RemoteQR
                url = urlparse(endpoint)
                if url.scheme != 'http' or not url.hostname or url.path not in ('', '/'):
                    raise ValueError('QR WORKER URL')
                remote = RemoteQR(host=url.hostname, port=url.port or 80,
                                  token=os.environ['SWUST_WORKER_TOKEN'])
                decoder = remote.decode
            last_report = time.monotonic()
            while True:
                with self.ready:
                    while (
                        not self.frames
                        and not self.capture_done
                        and not self.stop.is_set()
                    ):
                        self.ready.wait(0.1)
                    if not self.frames:
                        return
                    if self.cancelled or self.value is not None:
                        return
                    frame = self._next_frame()
                # 采集线程已完成裁剪和缩小，解码无需重复处理。
                if isinstance(frame, bytes) and remote is None:
                    from qr_mjpeg import decode_jpeg
                    found = decoder(decode_jpeg(frame))
                else:
                    found = decoder(frame)
                with self.ready:
                    self.decoded += 1
                    counts = (
                        self.captured,
                        self.decoded,
                        len(self.frames),
                        self.dropped,
                    )
                if time.monotonic() - last_report >= 2.0:
                    print(
                        "QR_SCAN captured=%d decoded=%d queued=%d dropped=%d" % counts,
                        flush=True,
                    )
                    last_report = time.monotonic()
                if found is None or not task_valid(found["value"]):
                    continue
                with self.lock:
                    if self.cancelled or self.value is not None:
                        return
                    self.value = found["value"]
                    self.compute_source = found.get("compute_source", "jetson" if remote is None else None)
                self.stop.set()
                with self.ready:
                    self.ready.notify_all()
                print("QR_PREFETCH value=%s" % found["value"], flush=True)
                try:
                    if isinstance(frame, bytes):
                        from qr_mjpeg import decode_jpeg
                        frame = decode_jpeg(frame)
                    archive_result(
                        found,
                        frame,
                        os.getenv(
                            "SWUST_RECOGNITION_ARCHIVE",
                            str(Path(__file__).resolve().parent / "recognition_runs"),
                        ),
                    )
                except (RecognitionError, OSError, ValueError, cv2.error) as exc:
                    print("QR evidence error:", exc, flush=True)
                return
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            with self.lock:
                self.error = (
                    str(exc) if isinstance(exc, RecognitionError) else "QR CAMERA"
                )
            self.stop.set()
            print("QR decode error:", exc, flush=True)
        finally:
            if remote is not None:
                remote.close()

    def close(self):
        with self.lock:
            self.cancelled = True
        self.stop.set()
        with self.ready:
            self.frames.clear()
            self.ready.notify_all()
        for worker in (self.capture_thread, self.decode_thread):
            if worker is not None:
                worker.join(timeout=2)
