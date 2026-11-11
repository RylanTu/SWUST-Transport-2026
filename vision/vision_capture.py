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
        self.material_warm_reader = None
        self.material_exposure_us = None

    def close_station(self):
        """只释放三圆采集，不影响独立的扫码线程。"""
        from station_remote import close
        close(self)
        if self.ring_capture is not None and self.ring_capture is not self.material_capture:
            self.ring_capture.release()
        self.ring_capture = None

    def stop_material_warm_reader(self):
        # 必须先退出读帧线程再释放/交接设备，超时则保留所有权供重试。
        if self.material_warm_reader is not None:
            self.material_warm_reader.close()
            self.material_warm_reader = None

    def prepare_material(self):
        """行驶期间排空缓存、收敛曝光，不识别、不发送运动坐标。"""
        self.close_station()
        if self.material_warm_reader is None:
            from dynamic_pick_service import LatestFrame
            capture = self.material()
            self.set_material_exposure(overview=True)
            self.material_warm_reader = LatestFrame(capture, 0)

    def set_material_exposure(self, overview, color=None):
        """总览自动曝光，精定位手动短曝光；只在阶段变化时写相机。"""
        if os.getenv('SWUST_GRIPPER_PHASE_EXPOSURE') != '1':
            return False
        from qr_capture import configure_positioning_controls
        if overview:
            exposure_us = 0
        elif str(color) == '3':
            exposure_us = int(os.getenv('SWUST_GRIPPER_BLUE_EXPOSURE_US','1500'))
        else:
            exposure_us = int(os.getenv('SWUST_GRIPPER_EXPOSURE_US','1500'))
        if self.material_exposure_us == exposure_us:
            return False
        device = os.getenv('SWUST_COLOR_CAMERA_MATERIAL',GRIPPER_CAMERA)
        if device.isdigit():
            device = '/dev/video'+device
        try:
            configure_positioning_controls(device,exposure_us=exposure_us)
        except (OSError,ValueError) as exc:
            self.material_exposure_us = None
            print('GRIPPER_EXPOSURE phase=%s failed: %s' % ('overview' if overview else 'precise',exc),flush=True)
            return True  # 控制可能已写入一部分，仍排除切换前的旧帧。
        self.material_exposure_us = exposure_us
        print('GRIPPER_EXPOSURE phase=%s exposure_us=%s' %
              ('overview' if overview else 'precise',exposure_us or 'auto'),flush=True)
        return True

    def close_material(self):
        self.stop_material_warm_reader()
        if self.material_capture is not None:
            if self.ring_capture is self.material_capture:
                self.ring_capture = None
            self.material_capture.release()
            self.material_capture = None

    def material(self):
        self.close_station()
        capture = self.material_capture
        if capture is None or not capture.isOpened():
            capture = open_camera(GRIPPER_CAMERA, cv2.CAP_V4L2, group="material")
            self.material_exposure_us = None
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
            self.close_material()
            if self.ring_capture is None or not self.ring_capture.isOpened():
                self.ring_capture = open_camera(
                    STATION_CAMERA, cv2.CAP_V4L2, group="ring", size=size
                )
                # UVC启动首帧曝光尚未收敛，实测会触发耗时的全图兜底。
                # 只在新打开时预热，不更改正式检测的双帧确认或原图精拟合。
                try:
                    for _ in range(4):
                        ok, frame = self.ring_capture.read()
                        if not ok or frame is None:
                            raise RecognitionError("STATION WARMUP FRAME ERROR")
                except Exception:
                    self.ring_capture.release()
                    self.ring_capture = None
                    raise
        if not self.ring_capture.isOpened():
            raise RecognitionError("CAMERA ERROR")
        return self.ring_capture

    def prepare_task(self):
        if self.task_capture is None or not self.task_capture.isOpened():
            source = os.getenv("SWUST_RECOGNITION_CAMERA", QR_CAMERA)
            device = int(source) if source.isdigit() else source
            try:
                exposure = configure_qr_exposure(device)
            except (OSError, ValueError) as exc:
                raise RecognitionError("QR EXPOSURE") from exc
            print(
                "QR_EXPOSURE device=%s settings=%s" % (source, exposure),
                flush=True,
            )
            from qr_mjpeg import open_task_camera
            capture = open_task_camera(device)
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
        self.stop_material_warm_reader()
        from station_remote import close as close_station_native
        close_station_native(self)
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
