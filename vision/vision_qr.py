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
    """最多缓存48张解码尺寸图，约75MB，而非48张全高清图。"""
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
        self.frames = deque(maxlen=48)
        self.captured = self.decoded = self.dropped = 0
        self.capture_thread = None
        self.decode_thread = None
        self.capture_done = False
        self.stop = threading.Event()
        self.cancelled = False
        self.value = None
        self.error = None

    def running(self):
        return (self.capture_thread is not None and self.capture_thread.is_alive()) or (
            self.decode_thread is not None and self.decode_thread.is_alive()
        )

    def snapshot(self):
        with self.lock:
            return self.value, self.error

    def start(self, capture=None):
        if self.running():
            return False
        with self.lock:
            self.value = None
            self.error = None
            self.cancelled = False
        with self.ready:
            self.frames.clear()
            self.captured = self.decoded = self.dropped = 0
            self.capture_done = False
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
                capture = open_camera(
                    int(camera) if camera.isdigit() else camera, group=None
                )
            if not capture.isOpened():
                raise RecognitionError("CAMERA ERROR")
            while not self.stop.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    if self.stop.is_set():
                        break
                    raise RecognitionError("FRAME ERROR")
                raw_frame = frame
                frame = task_scan_frame(crop_roi(frame, roi))
                recorder.submit(raw_frame, frame)
                # 任务板离开画面后仍解码已采窗口；只需一个有效任务码，不要求48帧一致。

                with self.ready:
                    self.captured += 1
                    if len(self.frames) == self.frames.maxlen:
                        self.dropped += 1
                    self.frames.append(frame)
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
        try:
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
                    if self.cancelled:
                        return
                    frame = self.frames.popleft()
                # 采集线程已完成裁剪和缩小，解码无需重复处理。
                found = read_moving_task_qr(frame)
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
                    if self.cancelled:
                        return
                    self.value = found["value"]
                self.stop.set()
                print("QR_PREFETCH value=%s" % found["value"], flush=True)
                try:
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
            self.stop.set()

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
