"""Jetson本地视觉诊断台，可看实时及中间结果；不启动正式串口服务，不发送运动命令。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np

from recognition import (
    KINDS,
    RecognitionError,
    Recognizer,
    color_mask as hsv_color_mask,
    StableResult,
    archive_result,
    barcode_views,
    crop_roi,
    make_frame,
    task_valid,
)

MODES = [
    "preview",
    "task",
    *KINDS.values(),
    "material_center",
    "station_coarse",
    "station_fine",
]
WINDOW = "SWUST visual test"
TILE_W, TILE_H = 640, 360


def camera_source(
    device, camera_type, size, sensor_id=0, fps=30, flip=0, usb_backend="v4l2"
):
    """USB使用V4L2节点，CSI原始拜耳图须经Argus转换。"""
    if camera_type == "csi":
        pipeline = (
            "nvarguscamerasrc sensor-id=%d ! "
            "video/x-raw(memory:NVMM), format=(string)NV12, framerate=(fraction)%d/1 ! "
            "nvvidconv flip-method=%d ! "
            "video/x-raw, width=(int)%d, height=(int)%d, format=(string)BGRx ! "
            "videoconvert ! video/x-raw, format=(string)BGR ! "
            "appsink max-buffers=1 drop=true sync=false"
        ) % (sensor_id, fps, flip, size[0], size[1])
        return pipeline, cv2.CAP_GSTREAMER
    if usb_backend == "gstreamer":
        node = "/dev/video" + device if device.isdigit() else device
        # 协商原生格式，必要时解码MJPEG后输出BGR。
        pipeline = (
            "v4l2src device=%s ! decodebin ! videoconvert ! "
            "video/x-raw,format=(string)BGR ! "
            "appsink max-buffers=2 drop=true sync=false"
        ) % json.dumps(node)
        return pipeline, cv2.CAP_GSTREAMER
    source = int(device) if device.isdigit() else device
    return source, cv2.CAP_V4L2 if os.name == "posix" else cv2.CAP_ANY


def color_mask(image, code):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    return hsv_color_mask(hsv, code)


def inspect_frame(frame, roi, mode, recognizer, color):
    """所有返回证据均来自同一采样帧。"""
    image = crop_roi(frame, roi).copy()
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    overlay = image.copy()
    if mode == "barcode":
        views = barcode_views(gray)
        mask = views[1] if len(views) == 3 else gray
    found = None
    packet_type = None
    if mode in ("color", "material_center"):
        mask = color_mask(image, color)
    if mode == "material_center":
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [
            c for c in contours if cv2.contourArea(c) >= max(100, mask.size * 0.01)
        ]
        # 目标有歧义时拒绝，不随意选物块。
        if len(contours) == 1:
            moments = cv2.moments(contours[0])
            if moments["m00"]:
                x = int(round(moments["m10"] / moments["m00"]))
                y = int(round(moments["m01"] / moments["m00"]))
                cv2.drawContours(overlay, contours, -1, (0, 255, 0), 2)
                cv2.drawMarker(overlay, (x, y), (0, 0, 255))
                ox, oy = roi[:2] if roi else (0, 0)
                found = dict(
                    kind=mode,
                    value=f"{x+ox:04}{y+oy:04}{color}",
                    confidence=None,
                    center=[x + ox, y + oy],
                )
        packet_type = "P"
    elif mode.startswith("station_"):
        fine = mode == "station_fine"
        # 与正式三圆定位使用同一标定、分辨率和圆参数。
        expected_size = (1920, 1080) if fine else (640, 480)
        if (frame.shape[1], frame.shape[0]) != expected_size:
            raise RecognitionError("STATION SIZE: use %dx%d" % expected_size)
        if roi:
            raise RecognitionError("STATION: clear ROI with R")
        target = np.array((955.0, 519.0) if fine else (316.0, 238.0))
        blurred = cv2.GaussianBlur(gray, (9, 9), 2)
        mask = cv2.Canny(blurred, 45, 90)  # 仅诊断使用；圆检测仍用平滑灰度。
        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT,
            dp=1.4,
            minDist=35 if fine else 18,
            param1=90,
            param2=28,
            minRadius=45 if fine else 14,
            maxRadius=210 if fine else 75,
        )
        clusters = []
        if circles is not None:
            for x, y, radius in circles[0]:
                cv2.circle(overlay, (int(x), int(y)), int(radius), (0, 255, 0), 2)
                point = np.array((float(x), float(y)))
                for cluster in clusters:
                    if np.linalg.norm(point - cluster["center"]) < (35 if fine else 14):
                        cluster["points"].append(point)
                        cluster["center"] = np.mean(cluster["points"], axis=0)
                        break
                else:
                    clusters.append(dict(points=[point], center=point))
            center = min(
                clusters,
                key=lambda c: (np.linalg.norm(c["center"] - target), -len(c["points"])),
            )["center"]
            x, y = (int(round(v)) for v in center)
            found = dict(
                kind=mode,
                value=f"{x:04}{y:04}2",
                confidence=None,
                center=[x, y],
                offset=[float(x - target[0]), float(y - target[1])],
            )
            cv2.drawMarker(overlay, (x, y), (0, 0, 255))
        cv2.drawMarker(overlay, tuple(target.astype(int)), (255, 0, 255))
        packet_type = "P"
    elif mode == "task":
        # 与正式程序一致：一个有效任务码或条码即可，无效则重试。
        for kind in ("qr", "barcode"):
            candidate = recognizer.recognize(image, kind)
            if candidate and task_valid(candidate["value"]):
                found = candidate
                break
        packet_type = "Q"
    elif mode != "preview":
        kind = "qr" if mode == "task" else mode
        found = recognizer.recognize(image, kind)
        if mode == "task" and found and not task_valid(found["value"]):
            raise RecognitionError("INVALID TASK CODE")
        packet_type = (
            "Q" if mode == "task" else next(k for k, v in KINDS.items() if v == mode)
        )
    return dict(
        found=found,
        packet_type=packet_type,
        gray=gray,
        mask=mask,
        overlay=overlay,
        frame=frame,
        roi=roi,
        mode=mode,
        color=color,
    )


class TestState:
    def __init__(self):
        self.reset()

    def reset(self):
        self.active = False
        self.sample = None
        self.stable = StableResult(3)
        self.anchor = None
        self.status = "READY: Enter to test; A to repeat"
        self.packet = None

    def start(self, mode, timeout):
        self.reset()
        self.active = True
        self.deadline = time.monotonic() + timeout if timeout > 0 else float("inf")
        self.stable = StableResult(
            5
            if mode.endswith(("coarse", "fine"))
            else (
                1
                if mode in ("task", "barcode")
                else (2 if mode in ("digits", "text") else 3)
            )
        )
        self.status = "TESTING"

    def accept(self, sample):
        self.sample = sample
        found = sample["found"]
        if sample["mode"] == "task" and found and not task_valid(found["value"]):
            found = None
        value = found["value"] if found else None
        if sample["mode"] in ("material_center", "station_coarse", "station_fine"):
            center = found.get("center") if found else None
            if (
                center is None
                or self.anchor is None
                or np.linalg.norm(np.array(center) - self.anchor) >= 5
            ):
                self.stable = StableResult(self.stable.required)
                self.anchor = np.array(center) if center else None
            # 5像素以内圆心抖动视为同一目标。
            value = (
                str(sample["color"])
                if center and sample["mode"] == "material_center"
                else ("center" if center else None)
            )
        confirmed = self.stable.update(value)
        self.status = "TESTING %d/%d" % (
            min(self.stable.count, self.stable.required),
            self.stable.required,
        )
        if confirmed and found:
            try:
                self.packet = make_frame(sample["packet_type"], found["value"])
                self.status = "PASS: stable result; UART preview only"
            except RecognitionError as exc:
                self.status = "FAIL: " + str(exc)
            self.active = False


def tile(canvas, image, x, y, title):
    """等比例留边显示，返回鼠标选区从显示图到原图的映射。"""
    scale = min(TILE_W / image.shape[1], (TILE_H - 28) / image.shape[0])
    width, height = max(1, round(image.shape[1] * scale)), max(
        1, round(image.shape[0] * scale)
    )
    left, top = x + (TILE_W - width) // 2, y + 28 + (TILE_H - 28 - height) // 2
    resized = cv2.resize(image, (width, height))
    if resized.ndim == 2:
        resized = cv2.cvtColor(resized, cv2.COLOR_GRAY2BGR)
    canvas[top : top + height, left : left + width] = resized
    cv2.putText(
        canvas,
        title,
        (x + 10, y + 21),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        1,
    )
    return left, top, width, height, image.shape[1], image.shape[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--camera", default=os.getenv("SWUST_RECOGNITION_CAMERA", "/dev/video0")
    )
    parser.add_argument("--other-camera", default="/dev/video_shang0")
    parser.add_argument("--camera-type", choices=("usb", "csi"), default="usb")
    parser.add_argument("--other-camera-type", choices=("usb", "csi"), default="usb")
    parser.add_argument(
        "--usb-backend",
        choices=("gstreamer", "v4l2"),
        default="gstreamer" if os.name == "posix" else "v4l2",
    )
    parser.add_argument("--csi-sensor-id", type=int, default=0)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--flip-method", type=int, choices=range(8), default=0)
    parser.add_argument(
        "--size", type=int, nargs=2, default=(640, 480), metavar=("W", "H")
    )
    parser.add_argument("--roi", type=int, nargs=4)
    parser.add_argument("--mode", choices=MODES, default="preview")
    parser.add_argument(
        "--language", default=os.getenv("SWUST_OCR_LANGUAGE", "eng+chi_sim")
    )
    parser.add_argument("--model-config", default=os.getenv("SWUST_3D_MODEL_CONFIG"))
    parser.add_argument(
        "--timeout",
        type=float,
        default=0,
        help="0: keep trying until stable; positive seconds: bounded test",
    )
    parser.add_argument("--window-pos", type=int, nargs=2, default=(0, 0))
    parser.add_argument("--fullscreen", action="store_true")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parent / "recognition_runs" / "visual_debug",
    )
    args = parser.parse_args()
    if min(args.size) <= 0 or args.timeout < 0 or not np.isfinite(args.timeout):
        parser.error("size must be positive and timeout nonnegative")
    if args.csi_sensor_id < 0 or args.fps <= 0:
        parser.error("sensor-id must be nonnegative and fps positive")
    state = TestState()
    index, color, roi = MODES.index(args.mode), "1", args.roi
    generation, repeat, future = 0, False, None
    next_repeat = 0.0
    mouse = dict(mapping=None, start=None, requested=None)
    cap = None
    detail = False
    executor = ThreadPoolExecutor(max_workers=1)
    recognizer = Recognizer(args.model_config, args.language)

    def on_mouse(event, x, y, flags, userdata):
        mapping = mouse["mapping"]
        if mapping is None:
            return
        left, top, width, height, fw, fh = mapping
        if (
            event == cv2.EVENT_LBUTTONDOWN
            and left <= x < left + width
            and top <= y < top + height
        ):
            mouse["start"] = (
                int((x - left) * fw / width),
                int((y - top) * fh / height),
            )
        elif event == cv2.EVENT_LBUTTONUP and mouse["start"] is not None:
            sx, sy = mouse.pop("start")
            mouse["start"] = None
            ex, ey = int(np.clip((x - left) * fw / width, 0, fw)), int(
                np.clip((y - top) * fh / height, 0, fh)
            )
            if abs(ex - sx) > 3 and abs(ey - sy) > 3:
                mouse["requested"] = (
                    min(sx, ex),
                    min(sy, ey),
                    abs(ex - sx),
                    abs(ey - sy),
                )

    def open_camera(device):
        source, backend = camera_source(
            device,
            args.camera_type,
            args.size,
            args.csi_sensor_id,
            args.fps,
            args.flip_method,
            args.usb_backend,
        )
        print("Opening %s camera: %s" % (args.camera_type, source), flush=True)
        capture = cv2.VideoCapture(source, backend)
        if args.camera_type == "usb" and args.usb_backend == "v4l2":
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.size[0])
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.size[1])
            capture.set(cv2.CAP_PROP_CONVERT_RGB, 1)
        if not capture.isOpened():
            capture.release()
            if args.camera_type == "csi":
                raise RecognitionError(
                    "CSI CAMERA ERROR: check Argus sensor-id, driver and nvarguscamerasrc plugin"
                )
            raise RecognitionError(
                "CAMERA ERROR: "
                + device
                + "\nCheck capture node with v4l2-ctl --list-devices; "
                "check permissions and other camera processes."
            )
        return capture

    try:
        cap = open_camera(args.camera)
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 1280, 940)
        cv2.moveWindow(WINDOW, *args.window_pos)
        cv2.setMouseCallback(WINDOW, on_mouse)
        fullscreen = args.fullscreen
        if fullscreen:
            cv2.setWindowProperty(
                WINDOW, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN
            )
        last_time, fps = time.monotonic(), 0.0
        while True:
            ok, frame = cap.read()
            if not ok:
                raise RecognitionError(
                    "FRAME ERROR: " + args.camera_type + " / " + args.camera
                )
            now = time.monotonic()
            fps = 0.9 * fps + 0.1 / max(now - last_time, 0.001)
            last_time = now
            if mouse["requested"] is not None:
                roi = mouse["requested"]
                mouse["requested"] = None
                generation += 1
                repeat = False
                state.reset()
            if state.active and now >= state.deadline:
                state.active = False
                repeat = False
                generation += 1
                state.status = "FAIL: NO STABLE RESULT (timeout)"
            if future is not None and future.done():
                job_generation, pending = future_generation, future
                future = None
                if job_generation == generation:
                    try:
                        sample = pending.result()
                        if state.active:
                            state.accept(sample)
                            if not state.active:
                                next_repeat = now + 1.0
                        elif MODES[index] == "preview":
                            state.sample = sample
                    except Exception as exc:
                        state.active = repeat = False
                        state.status = "FAIL: " + str(exc)
                        state.packet = None
                        print(state.status, flush=True)
            if repeat and not state.active and future is None and now >= next_repeat:
                state.start(MODES[index], args.timeout)
            if future is None and (state.active or MODES[index] == "preview"):
                future_generation = generation
                future = executor.submit(
                    inspect_frame, frame.copy(), roi, MODES[index], recognizer, color
                )
            canvas = np.full((940, 1280, 3), 25, np.uint8)
            raw = frame.copy()
            if roi:
                x, y, w, h = roi
                cv2.rectangle(raw, (x, y), (x + w, y + h), (0, 255, 255), 2)
            mouse["mapping"] = tile(
                canvas, raw, 0, 0, "1 LIVE CAMERA (drag here to select ROI)"
            )
            sample = state.sample
            if sample:
                tile(
                    canvas,
                    sample["overlay"],
                    640,
                    0,
                    "2 SAMPLED ROI / detection (last tested frame)",
                )
                tile(
                    canvas,
                    sample["gray"],
                    0,
                    360,
                    "3 GRAY (OCR limits input size; select a tight ROI)",
                )
                title = "4 OTSU diagnostic (codes/OCR/3D do not use this mask)"
                if MODES[index] in ("color", "material_center"):
                    title = "4 HSV mask: selected color " + color
                elif MODES[index].startswith("station_"):
                    title = "4 CANNY diagnostic (Hough uses blurred gray)"
                elif MODES[index] == "barcode":
                    title = "4 BARCODE enlarged gray (V: large live ROI window)"
                tile(canvas, sample["mask"], 640, 360, title)
            found = sample["found"] if sample else None
            camera_label = (
                ("CSI sensor %d" % args.csi_sensor_id)
                if args.camera_type == "csi"
                else "USB " + args.camera
            )
            lines = [
                f"Mode {index}: {MODES[index]} | {camera_label} | {frame.shape[1]}x{frame.shape[0]} | {fps:.1f} FPS",
                f'ROI: {roi or "FULL"} | Mask color: {color} | Repeat: {repeat} | '
                + state.status,
                "Result: "
                + (json.dumps(found, ensure_ascii=True) if found else "NONE"),
                "UART (not sent): "
                + (
                    " ".join("%02X" % b for b in state.packet)
                    if state.packet
                    else "NONE"
                ),
                "N/P mode | Enter test (task/barcode 1; OCR 2; other 3; station 5) | A repeat | X cancel | S save",
                "R clear ROI | C switch camera | H color 1..6 | F fullscreen | Q/Esc quit",
                "Modes: 0 preview, 1 task, 2 QR, 3 barcode, 4 shape, 5 digits, 6 text, 7 color, 8 3D",
                "       9 material center, 10 station coarse (640x480), 11 station fine (1920x1080)",
            ]
            lines[5] += " | V enlarged live ROI"
            for row, line in enumerate(lines):
                cv2.putText(
                    canvas,
                    line[:165],
                    (12, 745 + row * 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (220, 240, 220),
                    1,
                )
            cv2.imshow(WINDOW, canvas)
            if detail:
                try:
                    cv2.imshow("SWUST ROI detail", crop_roi(frame, roi))
                except RecognitionError:
                    pass
            key = cv2.waitKey(1) & 255
            # 旧Jetson窗口可见性属性可能返回−1或0，不能作为退出信号，否则预览会立即关闭。

            if key in (27, ord("q")):
                break
            if key in (
                ord("n"),
                ord("p"),
                ord("r"),
                ord("c"),
                ord("h"),
                ord("x"),
            ) or ord("0") <= key <= ord("9"):
                generation += 1
                state.reset()
                repeat = False
                if key in (ord("n"), ord("p")):
                    index = (index + (1 if key == ord("n") else -1)) % len(MODES)
                elif ord("0") <= key <= ord("9"):
                    index = key - ord("0")
                elif key == ord("r"):
                    roi = None
                elif key == ord("h"):
                    color = str(int(color) % 6 + 1)
                elif key == ord("c"):
                    cap.release()
                    args.camera, args.other_camera = args.other_camera, args.camera
                    args.camera_type, args.other_camera_type = (
                        args.other_camera_type,
                        args.camera_type,
                    )
                    cap = open_camera(args.camera)
                    roi = None
            elif key in (10, 13, ord("a")):
                generation += 1
                repeat = key == ord("a") and not repeat
                state.start(MODES[index], args.timeout)
                if MODES[index] == "preview":
                    state.active = repeat = False
                    state.status = "PREVIEW: choose mode with N or 1..9"
            elif key == ord("v"):
                detail = not detail
                if detail:
                    cv2.namedWindow("SWUST ROI detail", cv2.WINDOW_NORMAL)
                    cv2.resizeWindow("SWUST ROI detail", 1280, 720)
                else:
                    cv2.destroyWindow("SWUST ROI detail")
            elif key == ord("f"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(
                    WINDOW,
                    cv2.WND_PROP_FULLSCREEN,
                    cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL,
                )
            elif key == ord("s"):
                try:
                    record = dict(
                        found or dict(kind=MODES[index], value=None, confidence=None),
                        test_status=state.status,
                        roi=roi,
                        camera=camera_label,
                        mask_color=color,
                        uart_hex=state.packet.hex() if state.packet else None,
                    )
                    evidence = sample["frame"] if sample else frame
                    saved = archive_result(record, evidence, args.output)
                    print(json.dumps(saved, ensure_ascii=False), flush=True)
                    print("Saved to:", args.output, flush=True)
                except (OSError, RecognitionError, cv2.error) as exc:
                    print("Save failed:", exc, flush=True)
    except (RecognitionError, cv2.error, OSError) as exc:
        parser.exit(
            1, str(exc) + "\nRun from Jetson desktop with a GUI-enabled OpenCV build.\n"
        )
    finally:
        if cap is not None:
            cap.release()
        executor.shutdown(wait=True)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
