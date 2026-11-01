"""停车屏幕HSV采样协议，与网页共用保存的阈值。"""

import os
import re
import time
import cv2
import numpy as np
from recognition import (
    COLOR_CALIBRATION,
    RecognitionError,
    open_camera,
    crop_roi,
    make_frame,
)


def capture_calibration_points(cameras, group):
    """采样中心色块，屏幕只显示结果，不显示视频。"""
    cameras.close_positioning()
    source = os.getenv("SWUST_COLOR_CAMERA_" + group.upper(), "/dev/video0")
    capture = open_camera(
        int(source) if source.isdigit() else source, group=group, draft=True
    )
    if not capture.isOpened():
        capture.release()
        raise RecognitionError("CAMERA ERROR")
    points = []
    try:
        for _ in range(5):
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError("FRAME ERROR")
        controls = COLOR_CALIBRATION.draft["groups"][group]["controls"]
        if not controls:
            exposure = capture.get(cv2.CAP_PROP_EXPOSURE)
            balance = capture.get(cv2.CAP_PROP_WB_TEMPERATURE)
            auto_exposure = capture.get(cv2.CAP_PROP_AUTO_EXPOSURE)
            auto_balance = capture.get(cv2.CAP_PROP_AUTO_WB)
            if np.isfinite(exposure) and exposure != 0:
                if capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25):
                    if capture.set(cv2.CAP_PROP_EXPOSURE, exposure):
                        controls["exposure"] = exposure
                    else:
                        capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto_exposure)
            if np.isfinite(balance) and balance > 0:
                if capture.set(cv2.CAP_PROP_AUTO_WB, 0):
                    if capture.set(cv2.CAP_PROP_WB_TEMPERATURE, balance):
                        controls["white_balance"] = balance
                    else:
                        capture.set(cv2.CAP_PROP_AUTO_WB, auto_balance)
        deadline = time.monotonic() + 5
        while len(points) < 12 and time.monotonic() < deadline:
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError("FRAME ERROR")
            roi_text = os.getenv("SWUST_COLOR_ROI_" + group.upper(), "")
            if roi_text:
                roi = tuple(int(v) for v in roi_text.split(","))
                if len(roi) != 4:
                    raise RecognitionError("ROI ERROR")
            else:
                height, width = frame.shape[:2]
                w, h = max(10, width // 5), max(10, height // 5)
                roi = ((width - w) // 2, (height - h) // 2, w, h)
            patch = cv2.cvtColor(crop_roi(frame, roi), cv2.COLOR_BGR2HSV).reshape(-1, 3)
            points.append(patch[:: max(1, len(patch) // 200)].copy())
        if len(points) < 12:
            raise RecognitionError("CAL QUALITY")
        return np.concatenate(points)
    finally:
        capture.release()


def calibration_reply(
    sequence, event, group, code, quality=0, coverage=0, recognized="0"
):
    # M报文依次为4位十六进制序号、事件、组、颜色、3位质量、3位覆盖和结果或错误。
    return make_frame(
        "M",
        "{:04X}{}{}{}{:03d}{:03d}{}".format(
            sequence, event, group, code, quality, coverage, recognized
        ),
    )


def handle_color_calibration(cameras, data):
    match = re.fullmatch(r"~([0-9A-Fa-f]{4})([1-9])([12])([0-6])", data)
    if match is None:
        return None
    sequence = int(match.group(1), 16)
    action, group_id, code = match.group(2, 3, 4)
    group = "material" if group_id == "1" else "ring"
    quality, coverage, recognized = 0, 0, "0"
    try:
        if action == "1":
            COLOR_CALIBRATION.begin()
            event = "L" if COLOR_CALIBRATION.load_error else "A"
        elif action == "5":
            COLOR_CALIBRATION.cancel()
            event = "X"
        else:
            COLOR_CALIBRATION.require_active()
            if action == "4":
                COLOR_CALIBRATION.save()
                event = "W"
            elif action == "6":
                COLOR_CALIBRATION.reset(group)
                event = "D"
            elif code not in "123456":
                raise RecognitionError("CAL NO SAMPLE")
            elif action == "2":
                quality, coverage = COLOR_CALIBRATION.sample(
                    group, code, capture_calibration_points(cameras, group)
                )
                event = "P"
            elif action == "3":
                quality, coverage, recognized = COLOR_CALIBRATION.preview(
                    group, code, capture_calibration_points(cameras, group)
                )
                event = "T"
            else:
                quality, coverage = COLOR_CALIBRATION.tune(group, code, int(action) - 7)
                event = action
        return calibration_reply(
            sequence, event, group_id, code, quality, coverage, recognized
        )
    except (RecognitionError, OSError, ValueError, KeyError, cv2.error) as exc:
        errors = {
            "CAMERA ERROR": "1",
            "FRAME ERROR": "1",
            "CONTROL ERROR": "1",
            "CAL QUALITY": "2",
            "CAL NOT ACTIVE": "3",
            "CAL NO SAMPLE": "4",
            "CAL VERIFY": "4",
            "CAL CONFLICT": "6",
            "CAL BUSY": "8",
            "ROI ERROR": "9",
        }
        error = "5" if isinstance(exc, OSError) else errors.get(str(exc), "9")
        print("Color calibration error:", exc)
        return calibration_reply(sequence, "E", group_id, code, recognized=error)
