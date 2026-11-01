"""摄像头预览及持久化物块HSV阈值。"""

import copy
import json
import math
import threading
import time
import cv2
import numpy as np
from recognition import (
    open_camera,
    working_frame,
    material_top_circles,
    color_mask,
    COLOR_CALIBRATION,
)
from station_ring import find_station_center
from material_center_calibration import select_top_candidate, candidate_region_is_full
from material_circle_fast import material_color_mask
from calibration_motion import uart_users


def material_candidates(frame, config=None):
    """显示正式原料抓取可接受的完整顶面候选。"""
    rows = [
        row
        for row in material_top_circles(frame, None, hough_param2=15)
        if row["color"] != "2" or abs(row["r"] - 36) <= 36 * 0.2
    ]
    rows.extend(
        row
        for row in material_top_circles(frame, None, allow_black=True, hough_param2=15)
        if row["color"] == "5"
    )
    if frame is None or not config:
        return rows
    rows = [
        row
        for row in rows
        if candidate_region_is_full(frame, row, row["color"], color_mask)
    ]
    selected = []
    for row in sorted(rows, key=lambda item: item["quality"], reverse=True):
        if any(
            row["color"] == other["color"]
            and math.hypot(row["u"] - other["u"], row["v"] - other["v"])
            < max(row["r"], other["r"]) * 1.3
            for other in selected
        ):
            continue
        cluster = [
            other
            for other in rows
            if other["color"] == row["color"]
            and math.hypot(row["u"] - other["u"], row["v"] - other["v"])
            < row["r"] * 1.3
        ]
        selected.append(select_top_candidate(cluster, config))
    return selected


class CameraPanel:
    def color_threshold(self, data):
        """读取或保存实时识别使用的物块HSV范围。"""
        code = str(data.get("color", ""))
        if code not in "123456" or len(code) != 1:
            raise ValueError("请选择有效颜色")
        if data.get("operation") == "get":
            return dict(
                color=code,
                bands=copy.deepcopy(COLOR_CALIBRATION.ranges("material").get(code, [])),
            )
        if data.get("operation") != "save":
            raise ValueError("颜色阈值操作无效")
        bands = data.get("bands")
        if not isinstance(bands, list) or len(bands) not in (1, 2):
            raise ValueError("HSV 色带格式无效")
        updated = copy.deepcopy(COLOR_CALIBRATION.saved)
        updated["groups"]["material"]["ranges"][code] = bands
        COLOR_CALIBRATION.validate(updated)
        path = COLOR_CALIBRATION.path
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_name(path.name + ".tmp")
        temporary.write_text(
            json.dumps(updated, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        temporary.replace(path)
        COLOR_CALIBRATION.saved = updated
        self.event(
            "已保存%s色HSV阈值；原料识别即时使用"
            % ({"1": "红", "2": "黄", "3": "蓝", "4": "绿", "5": "黑", "6": "青"}[code])
        )
        return dict(ok=True, color=code, bands=copy.deepcopy(bands))

    def threshold_preview(self, code, bands=None):
        """在校正后的冻结图上显示当前或建议阈值掩膜。"""
        if str(code) not in "123456" or len(str(code)) != 1:
            raise ValueError("颜色无效")
        if bands is not None:
            candidate = copy.deepcopy(COLOR_CALIBRATION.saved)
            candidate["groups"]["material"]["ranges"][str(code)] = bands
            COLOR_CALIBRATION.validate(candidate)
        with self.lock:
            frozen = self.frozen
        if not frozen:
            raise ValueError("请先启动相机并冻结一帧画面")
        frame = cv2.imdecode(np.frombuffer(frozen, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("冻结图像无法读取")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = (
            color_mask(hsv, str(code), "material")
            if bands is None
            else material_color_mask(hsv, str(code), bands)
        )
        overlay = frame.copy()
        overlay[mask > 0] = (40, 220, 90)
        preview = cv2.addWeighted(frame, 0.58, overlay, 0.42, 0)
        cv2.putText(
            preview,
            "HSV mask: " + str(code) + "  pixels: " + str(int(cv2.countNonZero(mask))),
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 255),
            2,
        )
        ok, jpg = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 88])
        if not ok:
            raise ValueError("阈值预览生成失败")
        return jpg.tobytes()

    def start_camera(self):
        if uart_users(self.port):
            raise ValueError(
                "正式视觉或其他程序正在使用串口，请等自动对齐并暂停后再开预览"
            )
        with self.lock:
            if self.camera_thread and self.camera_thread.is_alive():
                return
            self.camera_stop.clear()
            self.state.update(camera="启动中", error=None)
            self.camera_thread = threading.Thread(
                target=self.camera_worker, daemon=True
            )
            self.camera_thread.start()

    def set_vision_mode(self, mode):
        if mode not in ("material", "ring"):
            raise ValueError("视觉模式无效")
        with self.lock:
            if self.state["vision_mode"] != mode:
                self.state["vision_mode"] = mode
                self.state["candidates"] = []
                self.state["recognition_error"] = None
        self.event(
            "视觉预览模式：" + ("原料物块" if mode == "material" else "加工区圆环")
        )

    def stop_camera(self):
        self.camera_stop.set()
        if self.camera_thread:
            self.camera_thread.join(timeout=3)
        with self.lock:
            self.frozen = None
            self.frozen_id = None
            self.frozen_candidates = []
            self.frozen_detection_error = None

    def camera_worker(self):
        cap = None
        try:
            cap = open_camera("csi:0", group="material")
            if not cap.isOpened():
                raise RuntimeError("相机打开失败")
            with self.lock:
                self.state["camera"] = "实时预览"
            while not self.camera_stop.is_set():
                ok, native = cap.read()
                if not ok:
                    raise RuntimeError("相机读取失败")
                with self.lock:
                    self.native_frame = native.copy()
                    self.native_sequence += 1
                    self.native_at = time.monotonic()
                raw = working_frame(native)
                with self.lock:
                    self.raw_frame = raw.copy()
                with self.lock:
                    s = dict(self.settings)
                    mode = self.state["vision_mode"]
                rows = []
                if mode == "ring":
                    frame = self.workflow.correct(raw)
                    target_u, target_v = s["center_u"], s["center_v"]
                    result = find_station_center(frame, target=(target_u, target_v))
                    if result is not None:
                        for u, v, r in result["circles"]:
                            cv2.circle(
                                frame, (round(u), round(v)), round(r), (255, 160, 40), 1
                            )
                        u, v, r = result["u"], result["v"], result["r"]
                        rows.append(
                            dict(
                                u=round(u, 1),
                                v=round(v, 1),
                                r=round(r, 1),
                                kind="ring",
                                du=round(u - target_u, 1),
                                dv=round(v - target_v, 1),
                            )
                        )
                        cv2.circle(
                            frame, (round(u), round(v)), round(r), (0, 230, 130), 2
                        )
                else:
                    frame = self.workflow.correct(raw)
                    target_u, target_v = s["center_u"], s["center_v"]
                    # 预览与冻结图使用同一颜色候选；固定36像素半径会漏掉较大顶面。

                    try:
                        material_rows = material_candidates(
                            frame, self.workflow.snapshot().get("height_grasp")
                        )
                        recognition_error = None
                    except Exception as exc:
                        material_rows = []
                        recognition_error = str(exc)[:200]
                    with self.lock:
                        self.state["recognition_error"] = recognition_error
                    for candidate in material_rows:
                        u, v, r = candidate["u"], candidate["v"], candidate["r"]
                        rows.append(
                            dict(
                                u=round(u, 1),
                                v=round(v, 1),
                                r=round(r, 1),
                                color=candidate["color"],
                                kind="material",
                                du=round(u - target_u, 1),
                                dv=round(v - target_v, 1),
                            )
                        )
                        cv2.circle(
                            frame, (round(u), round(v)), round(r), (0, 230, 130), 2
                        )
                cv2.line(
                    frame,
                    (round(target_u), 0),
                    (round(target_u), 479),
                    (0, 220, 255),
                    1,
                )
                cv2.line(
                    frame,
                    (0, round(target_v)),
                    (639, round(target_v)),
                    (0, 220, 255),
                    1,
                )
                cv2.rectangle(frame, (0, 0), (639, 479), (255, 130, 0), 1)
                cv2.putText(
                    frame,
                    "%s target U %.1f V %.1f" % (mode, target_u, target_v),
                    (12, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 220, 255),
                    1,
                )
                if rows:
                    c = rows[0]
                    cv2.putText(
                        frame,
                        "circle %.1f %.1f  error %.1f %.1f"
                        % (c["u"], c["v"], c["du"], c["dv"]),
                        (12, 465),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 230, 130),
                        1,
                    )
                ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok:
                    with self.lock:
                        self.jpeg = jpg.tobytes()
                        self.jpeg_at = time.monotonic()
                        self.state["candidates"] = rows
                self.camera_stop.wait(0.1)
        except Exception as exc:
            with self.lock:
                self.state["camera"] = "错误：" + str(exc)
            self.event("预览失败：" + str(exc))
        finally:
            if cap:
                cap.release()
            with self.lock:
                if not self.state["camera"].startswith("错误"):
                    self.state["camera"] = "关闭"
                self.jpeg = None
                self.jpeg_at = 0
                self.state["candidates"] = []
                self.state["recognition_error"] = None
                self.raw_frame = None

    def freeze(self):
        with self.lock:
            if self.raw_frame is None or time.monotonic() - self.jpeg_at > 2:
                raise ValueError("先启动相机，等待实时画面")
            frame = self.workflow.correct(self.raw_frame)
            ok, jpg = cv2.imencode(".jpg", frame)
            if not ok:
                raise ValueError("冻结画面失败")
            self.frozen = jpg.tobytes()
        return {"ok": True}
