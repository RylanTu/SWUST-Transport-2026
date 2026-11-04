from camera_bindings import STATION_CAMERA, QR_CAMERA, GRIPPER_CAMERA

"""统一管理扫码、随夹爪运动的物块相机、仅随回转的三圆相机。"""
import os
import cv2
from recognition import open_camera, RecognitionError
from qr_capture import configure_qr_exposure


class Cameras:
    def __init__(self):
        self.material_capture = None
        self.ring_capture = None
        self.task_capture = None

    def material(self):
        capture = self.material_capture
        if capture is None or not capture.isOpened():
            capture = open_camera(GRIPPER_CAMERA, cv2.CAP_V4L2, group="material")
            self.material_capture = capture
            try:
                if not capture.isOpened():
                    raise RecognitionError("CAMERA ERROR")
                for _ in range(12):
                    ok, frame = capture.read()
                    if not ok or frame is None:
                        raise RecognitionError("FRAME ERROR")
            except Exception:
                capture.release()
                self.material_capture = None
                raise
        return capture

    def ring(self, size):
        material_source = os.getenv("SWUST_COLOR_CAMERA_MATERIAL", GRIPPER_CAMERA)
        ring_source = os.getenv("SWUST_COLOR_CAMERA_RING", STATION_CAMERA)
        if material_source == ring_source:
            if (
                self.ring_capture is not None
                and self.ring_capture is not self.material_capture
            ):
                self.ring_capture.release()
            self.ring_capture = self.material()
        else:
            if self.material_capture is not None:
                self.material_capture.release()
            if self.ring_capture is None or not self.ring_capture.isOpened():
                self.ring_capture = open_camera(
                    STATION_CAMERA, cv2.CAP_V4L2, group="ring", size=size
                )
        if not self.ring_capture.isOpened():
            raise RecognitionError("CAMERA ERROR")
        return self.ring_capture

    def prepare_task(self):
        if self.task_capture is None or not self.task_capture.isOpened():
            source = os.getenv("SWUST_RECOGNITION_CAMERA", QR_CAMERA)
            device = int(source) if source.isdigit() else source
            try:
                configure_qr_exposure(device)
            except (OSError, ValueError) as exc:
                raise RecognitionError("QR EXPOSURE") from exc
            print(
                "QR_EXPOSURE device=%s auto_exposure=1 auto_frame_rate=0" % source,
                flush=True,
            )
            capture = open_camera(device, group=None)
            try:
                if not capture.isOpened():
                    raise RecognitionError("CAMERA ERROR")
                for _ in range(4):
                    ok, frame = capture.read()
                    if not ok or frame is None:
                        raise RecognitionError("FRAME ERROR")
            except Exception:
                capture.release()
                raise
            self.task_capture = capture
        return self.task_capture

    def take_task(self):
        # 摄像头所有权交给扫码线程，由该线程释放。
        capture, self.task_capture = self.task_capture, None
        return capture

    def close_positioning(self):
        if (
            self.ring_capture is not None
            and self.ring_capture is not self.material_capture
        ):
            self.ring_capture.release()
        if self.material_capture is not None:
            self.material_capture.release()
        self.ring_capture = self.material_capture = None

    def close(self):
        self.close_positioning()
        if self.task_capture is not None:
            self.task_capture.release()
            self.task_capture = None
