"""物块与工位定位，坐标始终使用保存的映射。"""

import os
import json
import time
from pathlib import Path
import cv2
import numpy as np
from recognition import (
    RecognitionError,
    working_frame,
    material_top_circles,
    color_mask,
)
from material_circle_fast import target_circles, undistort_maps
from height_grasp import (
    GraspDistanceError,
    solve as solve_height_grasp,
    target_height_mm as resolve_height_grasp,
    pixel_at_reference_height,
    compensated_pose,
    pixel_for_body_xy_at_reference,
)
from station_ring import (
    find_station_center,
    load_station_target,
    fine_station_crop,
    coarse_packet_center,
    station_coarse_packet,
    station_undistort,
    save_station_failure,
    station_joint_center,
    station_fine_packet,
    fine_station_roi,
)
from material_center_calibration import (
    center_bias,
    select_top_candidate,
    candidate_region_is_full,
)
from vision_protocol import MSG_POSITION, MSG_ERROR
from station_failure_writer import StationFailureWriter
from station_trace import StationTrace, StationTraceWriter

_station_failure_writer = None
_station_trace_writer = None


def read_raw_frame(capture):
    if capture is None or not capture.isOpened():
        raise RecognitionError("CAMERA ERROR")
    ok, frame = capture.read()
    if not ok or frame is None:
        raise RecognitionError("FRAME ERROR")
    if frame.shape[:2] in ((1080, 1920), (2464, 3264)):
        return working_frame(frame)
    if frame.shape[:2] != (480, 640):
        raise RecognitionError("RAW FRAME SIZE")
    return frame


def load_height_vision_config():
    """每次原料请求读取已保存并验证的地面映射。"""
    path = Path(
        os.getenv(
            "SWUST_GEOMETRY_CONFIG",
            str(Path(__file__).resolve().parent / "calibration_workflow.json"),
        )
    )
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        raise RecognitionError("RAW NEED CAL") from exc
    config = data.get("height_grasp")
    if (
        not config
        or config.get("mapping_source") != "measured_plane"
        or config.get("pixel_input") != "undistorted"
        or not data.get("plane")
    ):
        raise RecognitionError("RAW NEED CAL")
    return config


def run_height_grasp_target(
    cameras,
    send,
    color,
    height_mm=None,
    allowed_colors=None,
    detector=material_top_circles,
    mask_fn=color_mask,
):
    """在校正图识别顶面圆心；可传入顶面离地高度，只转换输出UV到主控参考平面，不改变报文结构和夹爪下降量。"""
    from raw_color_first import RAW_CENTER_FALLBACK_SECONDS

    started = time.monotonic()  # 上一原料或车上动作后的新请求。
    config = load_height_vision_config()
    capture = cameras.material()
    if allowed_colors:
        from raw_color_first import pending_circles

        allowed_colors = tuple(str(c) for c in allowed_colors)
        color = allowed_colors[0]
    tracked_colour = None
    search_state = {}  # 搜索策略不跨抓取请求继承。
    target_height = resolve_height_grasp(config, color, height_mm)
    matrix = np.asarray(config["camera_matrix"], dtype=float)
    distortion = np.asarray(config["distortion"], dtype=float)
    # 固定640×480标定下与原校正等价。
    # 跨请求缓存校正表，保存的标定变化后自动失效。
    map_x, map_y = undistort_maps(matrix, distortion)
    capture_seconds = detect_seconds = 0.0
    frame_count = empty_count = unstable_count = 0
    outside_count = 0
    last_outside_log = started - 1
    previous = None
    centers = []
    missed = 0
    # 识别失败返回错误，绝不把画面中心作为未经验证的物块。

    while True:
        if time.monotonic() - started >= RAW_CENTER_FALLBACK_SECONDS:
            raise RecognitionError("RAW TARGET TIMEOUT")
        tick = time.monotonic()
        frame = cv2.remap(read_raw_frame(capture), map_x, map_y, cv2.INTER_LINEAR)
        capture_seconds += time.monotonic() - tick
        frame_count += 1
        region_cache = {}  # 每张新图包括恢复图都重新生成状态。
        # 所有颜色共用实测顶面尺寸，小红标记或大地面彩环不能作抓取目标。

        expected_radius = 36
        tick = time.monotonic()
        if allowed_colors:
            rows = pending_circles(
                frame,
                allowed_colors,
                detector,
                mask_fn,
                expected_radius,
                previous,
                tracked_colour,
                missed,
                search_state,
            )
            viable = []
            for candidate in rows:
                candidate_colour = str(candidate["color"])
                if not candidate_region_is_full(
                    frame, candidate, candidate_colour, mask_fn, region_cache
                ):
                    continue
                try:
                    candidate_height = resolve_height_grasp(
                        config, candidate_colour, height_mm
                    )
                    bu, bv = center_bias(
                        config, candidate_colour, candidate["u"], candidate["v"]
                    )
                    pose = compensated_pose(
                        config,
                        candidate["u"] + bu,
                        candidate["v"] + bv,
                        height_mm=candidate_height,
                        input_undistorted=True,
                    )
                    if pose["correction_x_mm"] or pose["correction_y_mm"]:
                        pu, pv = pixel_for_body_xy_at_reference(
                            config, pose["x_mm"], pose["y_mm"]
                        )
                    else:
                        pu, pv = pixel_at_reference_height(
                            config,
                            candidate["u"] + bu,
                            candidate["v"] + bv,
                            candidate_height,
                        )
                    if not 0 <= round(pu) <= 639 or not 0 <= round(pv) <= 479:
                        continue
                    solve_height_grasp(config, round(pu), round(pv))
                except GraspDistanceError:
                    outside_count += 1
                    continue  # 其他待取颜色可能已在机械臂可达范围内。
                viable.append(candidate)
            rows = viable
        else:
            rows = target_circles(
                frame,
                color,
                detector,
                mask_fn,
                expected_radius,
                previous,
                force_full=missed >= 2,
            )
        detect_seconds += time.monotonic() - tick
        if not rows:
            empty_count += 1
            centers = []
            missed += 1
            if missed >= 2:
                previous = None
            continue
        if allowed_colors and previous is not None:
            same_colour = [r for r in rows if str(r["color"]) == tracked_colour]
            if same_colour:
                rows = same_colour
            else:
                previous = None
                centers = []
        if previous is not None:
            row = min(
                rows,
                key=lambda r: (r["u"] - previous[0]) ** 2 + (r["v"] - previous[1]) ** 2,
            )
            if (row["u"] - previous[0]) ** 2 + (row["v"] - previous[1]) ** 2 > 8**2:
                centers = []
                missed += 1
                if missed >= 2:
                    previous = None
                continue
        else:
            row = select_top_candidate(rows, config)
        if allowed_colors:
            color = str(row["color"])
            if color != tracked_colour:
                centers = []
                previous = None
            tracked_colour = color
            target_height = resolve_height_grasp(config, color, height_mm)
        if not allowed_colors and not candidate_region_is_full(
            frame, row, color, mask_fn, region_cache
        ):
            centers = []
            missed += 1
            if missed >= 2:
                previous = None
            continue
        missed = 0
        uv = np.array([row["u"], row["v"]], dtype=float)
        if previous is not None and np.linalg.norm(uv - previous) <= 3:
            centers.append(uv)
        else:
            unstable_count += 1
            centers = [uv]
        previous = uv
        # 颜色、完整顶面及圆几何已在上面验证。
        # 两个相邻稳定圆心即可确认，避免等待物块转过大半圈。
        if time.monotonic() - started >= RAW_CENTER_FALLBACK_SECONDS:
            raise RecognitionError("RAW TARGET TIMEOUT")
        if len(centers) >= 2:
            averaged = np.mean(centers, axis=0)
            detected_u, detected_v = float(averaged[0]), float(averaged[1])
            bias_u, bias_v = center_bias(config, color, detected_u, detected_v)
            corrected_u, corrected_v = detected_u + bias_u, detected_v + bias_v
            try:
                solved = compensated_pose(
                    config,
                    corrected_u,
                    corrected_v,
                    height_mm=target_height,
                    input_undistorted=True,
                )
                if solved["correction_x_mm"] or solved["correction_y_mm"]:
                    output_u, output_v = pixel_for_body_xy_at_reference(
                        config, solved["x_mm"], solved["y_mm"]
                    )
                else:
                    output_u, output_v = pixel_at_reference_height(
                        config, corrected_u, corrected_v, target_height
                    )
                packet_u, packet_v = round(output_u), round(output_v)
                if not 0 <= packet_u <= 639 or not 0 <= packet_v <= 479:
                    # 边缘目标可能超出主控像素编码范围，应等待可编码观察，不能截断XY映射。

                    outside_count += 1
                    now = time.monotonic()
                    if now - last_outside_log >= 1:
                        print(
                            "RAW_SKIP color=%s reason=HEIGHT_PIXEL_RANGE detected=%.1f,%.1f encoded=%d,%d"
                            % (color, detected_u, detected_v, packet_u, packet_v),
                            flush=True,
                        )
                        last_outside_log = now
                    previous = None
                    centers = []
                    continue
                # 按像素取整后再检查主控原公式实际算出的机械位置。
                encoded = solve_height_grasp(
                    config, packet_u, packet_v, input_undistorted=True
                )
            except GraspDistanceError as exc:
                # 等待目标颜色转入可达范围，丢弃旧种子以重新获得其他可达位置。

                outside_count += 1
                now = time.monotonic()
                if now - last_outside_log >= 1:
                    print(
                        "RAW_RETRY color=%s reason=PUSH_RANGE detail=%s" % (color, exc),
                        flush=True,
                    )
                    last_outside_log = now
                previous = None
                centers = []
                missed = 0
                continue
            error = np.hypot(
                encoded["x_mm"] - solved["x_mm"], encoded["y_mm"] - solved["y_mm"]
            )
            if error > 2:
                raise RecognitionError("HEIGHT MAP ERROR")
            print(
                "RAW circle: U=%.1f V=%.1f bias=%.1f,%.1f top=%.1f sent=%d,%d XY error=%.2f mm push=%.1f yaw=%.1f lift=%.1f"
                % (
                    detected_u,
                    detected_v,
                    bias_u,
                    bias_v,
                    target_height,
                    packet_u,
                    packet_v,
                    error,
                    encoded["push_mm"],
                    encoded["yaw_deg"],
                    encoded["lift_mm"],
                ),
                flush=True,
            )
            print(
                "RAW_TIMING color=%s total_ms=%.0f frames=%d capture_ms=%.0f detect_ms=%.0f empty=%d unstable=%d outside=%d"
                % (
                    color,
                    (time.monotonic() - started) * 1000,
                    frame_count,
                    capture_seconds * 1000,
                    detect_seconds * 1000,
                    empty_count,
                    unstable_count,
                    outside_count,
                ),
                flush=True,
            )
            try:
                from material_center_calibration import queue_raw_observation

                queue_raw_observation(
                    frame,
                    dict(
                        color=str(color),
                        u=detected_u,
                        v=detected_v,
                        source="detected_circle",
                        colour_verified=True,
                        radius=float(row["r"]),
                        quality=float(row.get("quality", 0)),
                        packet_u=int(packet_u),
                        packet_v=int(packet_v),
                        push_mm=float(encoded["push_mm"]),
                        yaw_deg=float(encoded["yaw_deg"]),
                    ),
                    str(Path(__file__).resolve().parent / "raw_target_captures"),
                )
            except Exception as exc:
                print("RAW archive skipped:", exc, flush=True)
            # F表示待取颜色请求的回复；旧单色请求保留0，避免把工位或车上识别当成原料抓取。

            send(
                "%04d%04d%s%s"
                % (packet_u, packet_v, color, "F" if allowed_colors else "0"),
                MSG_POSITION,
            )
            return


def station_view(frame, fine=False, target=(340.0, 140.0), calibration=None):
    """裁剪和圆心拟合前先校正原始像素。"""
    if calibration is None:
        calibration = load_height_vision_config()
    try:
        if fine and frame.shape[:2] == (2464, 3264):
            roi = fine_station_roi(frame.shape, target)
            return station_undistort(
                frame, calibration["camera_matrix"], calibration["distortion"], roi=roi
            )
        frame = station_undistort(
            frame, calibration["camera_matrix"], calibration["distortion"]
        )
    except (KeyError, ValueError, TypeError, cv2.error) as exc:
        raise RecognitionError(
            "STATION TARGET"
            if fine and frame.shape[:2] == (2464, 3264)
            else "STATION CALIBRATION"
        ) from exc
    if frame.shape[:2] == (2464, 3264):
        if fine:
            try:
                return fine_station_crop(frame, target)
            except ValueError:
                raise RecognitionError("STATION TARGET")
        return frame  # 小图圆检测生成种子，原图边缘细拟合。
    elif frame.shape[:2] != (1080, 1920):
        raise RecognitionError("STATION SIZE")
    return frame if fine else working_frame(frame, (640, 480))


def run_station_center(cameras, send, precision="coarse", archive=False,
                       calibrated_camera=None, calibrated_target=None, metric_tenths=False):
    """
    检测粗加工区/暂存区三组同心圆的中间位。
    不做数字OCR：目标位1/2/3由STM32的机械位姿表决定。
    """
    cameras.station_compute_source = None
    cameras.station_angle_deviation_deg = None
    fine = precision == "fine"
    try:
        target = load_station_target() if calibrated_target is None else calibrated_target
        calibration = load_height_vision_config() if calibrated_camera is None else calibrated_camera
    except (RecognitionError, OSError, ValueError, KeyError, TypeError) as exc:
        print("STATION target error:", exc)
        send("STATION TARGET", MSG_ERROR)
        return False
    # 仅持料标定粗定位启用批处理；其他视觉模式继续走原实现。
    from station_remote import enabled as batch_enabled, locate as batch_locate, StationImageRejected
    remote_only=batch_enabled() or os.getenv('SWUST_STATION_REMOTE_ONLY')=='1'
    local_batch=os.getenv('SWUST_STATION_LOCAL_BATCH')=='1' and not remote_only
    if local_batch:
        from station_local_batch import locate as batch_locate
    if calibrated_camera is not None and not fine and (local_batch or remote_only):
        try:
            cameras.station_angle_deviation_deg=None
            center = None
            for attempt in range(3 if remote_only else 1):
                center = batch_locate(cameras, calibrated_camera, target)
                if center is not None:break
                if remote_only:
                    print('STATION_PC_RETRY attempt=%d; local computation disabled' % (attempt+1),flush=True)
        except StationImageRejected as exc:
            # 图像连续拒绝不能伪装成网络故障并重开相机、再等待本地8秒。
            cameras.station_compute_source = 'jetson' if local_batch else 'pc'
            print('STATION_IMAGE_REJECTED %s' % exc, flush=True)
            send('STATION UNSTABLE', MSG_ERROR)
            return False
        if center is not None:
            cameras.station_compute_source = 'jetson' if local_batch else 'pc'
            from held_station_profile import held_metric_packet
            try:
                packet = held_metric_packet(center, target, calibrated_camera, False, metric_tenths=metric_tenths)
            except ValueError:
                send("STATION RANGE", MSG_ERROR)
                return False
            send(packet, MSG_POSITION)
            return True
        if remote_only:
            cameras.station_compute_source='pc_unavailable'
            send('STATION PC OFF',MSG_ERROR)
            return False
    width, height = (1920, 1080) if fine else (640, 480)
    try:
        capture = cameras.ring((width, height))
    except (RecognitionError, OSError, ValueError, cv2.error) as exc:
        print("STATION camera open error: %s: %s" % (type(exc).__name__, exc), flush=True)
        send("camera_error", MSG_ERROR)
        return False
    if not capture.isOpened():
        send("camera_error", MSG_ERROR)
        return False
    stable_required = 5 if calibrated_camera is not None else 2
    center_samples = []
    line_samples = []
    sample_kind = None
    search_samples = []
    started = time.time()
    last_frame = None
    frames_read = 0
    frames_detected = 0
    capture_seconds = view_seconds = detect_seconds = 0.0
    blank_frames = 0
    no_ground_rings = False
    coarse_previous = None
    trace = None
    if archive:
        global _station_trace_writer
        if _station_trace_writer is None:
            _station_trace_writer = StationTraceWriter(
                os.getenv(
                    "SWUST_STACK_TRACE_ARCHIVE",
                    str(Path(__file__).resolve().parent / "stack_alignment_captures"),
                ),
                keep=400 if os.getenv("SWUST_STATION_TRACE_ALL") == "1" else 80,
            )
        trace = StationTrace(_station_trace_writer, precision, target)

    while time.time() - started < 8.0:
        tick = time.monotonic()
        ok, frame = capture.read()
        capture_seconds += time.monotonic() - tick
        if not ok:
            time.sleep(0.03)
            continue
        raw_frame = frame
        tick = time.monotonic()
        try:
            full_view = (
                station_view(frame, False, target, calibration) if fine else None
            )
            # 每帧全幅校正只做一次，精定位选区复用同一原始像素，避免重复映射。

            frame = (
                fine_station_crop(full_view, target)
                if fine and full_view.shape[:2] == (2464, 3264)
                # 实测三圆矩阵在1080p原像素拟合；纯运动粗协议也保留原图细拟合。
                else station_view(frame, fine or calibrated_camera is not None, target, calibration)
            )
        except RecognitionError as exc:
            print("STATION view error:", exc)
            send(str(exc), MSG_ERROR)
            return False
        view_seconds += time.monotonic() - tick
        last_frame = frame
        frames_read += 1
        diagnostics = {}
        cameras.station_compute_source = 'jetson'
        tick = time.monotonic()
        if fine:
            result = station_joint_center(
                full_view,
                frame,
                target,
                previous=(center_samples[-1] if center_samples else None),
                line_previous=coarse_previous,
                diagnostics=diagnostics,
            )
        else:
            result = find_station_center(
                frame,
                fine=False,
                target=target,
                previous=coarse_previous,
                diagnostics=diagnostics,
                fast_only=calibrated_camera is not None and frames_read <= 2,
            )
        frame_detect_seconds = time.monotonic() - tick
        detect_seconds += frame_detect_seconds
        print("STATION_FRAME n=%d ms=%.0f method=%s found=%d" %
              (frames_read, frame_detect_seconds*1000,
               diagnostics.get("candidate_method", "tracking" if coarse_previous else "full"),
               result is not None), flush=True)
        diagnostics.update(detect_ms=round(frame_detect_seconds*1000, 2),
                           source_shape=list(raw_frame.shape),
                           source_mean=float(np.mean(raw_frame[::16, ::16])))
        if trace is not None:
            trace.observe(
                raw_frame, full_view if fine else frame, frame, result, diagnostics
            )
        blank_frames = blank_frames + 1 if diagnostics.get("ground_rings") == 0 else 0
        if not fine and blank_frames >= 3:
            no_ground_rings = True
            break
        if result is None:
            coarse_previous = None
            center_samples = []
            line_samples = []
            continue
        coarse_previous = result.get("line_circles") if fine else result.get("circles")
        frames_detected += 1
        kind = result.get("kind", "center")
        identity = (kind, result.get("search_axis", "x"))
        if identity != sample_kind:
            center_samples, line_samples, search_samples = [], [], []
        sample_kind = identity
        center = (float(result["u"]), float(result["v"]))

        # 标定对位采用5张新图的均值；每次底盘移动后重新采样，不混入移动前结果。

        # 和电脑五帧验收一致：比较整个窗口，不能把每帧的小漂移当停稳。
        # 视觉连线角度不作为IMU对齐的门槛。
        if center_samples and (
            np.linalg.norm(np.array(center_samples) - np.array(center), axis=1).max()
            > (12 if fine else 4)
        ):
            center_samples = []
            line_samples = []
            search_samples = []
        center_samples.append(center)
        center_samples = center_samples[-stable_required:]
        line_samples.append(float(result["line_angle_deg"]))
        line_samples = line_samples[-stable_required:]
        if kind == "search":
            search_samples.append(float(result["search_mm"]))
            search_samples = search_samples[-stable_required:]
        if len(center_samples) >= stable_required:
            # 在线性标定矩阵下，先平均亚像素圆心等价于平均毫米偏差。
            # 不平均已量化报文，保留跳变重置和原来的到位容差。
            reducer = np.mean if calibrated_camera is not None else np.median
            center = tuple(float(value) for value in reducer(center_samples, axis=0))
            print("STATION_AVERAGE n=%d span_px=%.3f,%.3f" %
                  (len(center_samples), *np.ptp(center_samples, axis=0)), flush=True)
            try:
                if kind == "search":
                    if calibrated_camera is not None:
                        # 原两圆搜索距离假设旧镜头朝向，持料相机不能照搬方向。
                        send('HELD THREE RINGS', MSG_ERROR)
                        return False
                    packet = station_coarse_packet(
                        dict(
                            kind="search",
                            search_axis=result.get("search_axis", "x"),
                            search_mm=float(np.median(search_samples)),
                        )
                    )
                    print("STATION two-ring search packet=%s" % packet)
                    send(packet, MSG_POSITION)
                    if trace is not None:
                        trace.finish("search", packet)
                    return True
                packet_center = (
                    tuple(int(round(value)) for value in center)
                    if fine
                    else coarse_packet_center(center, target)
                )
                packet = (
                    station_fine_packet(
                        dict(
                            u=center[0],
                            v=center[1],
                            line_angle_deg=float(np.median(line_samples)),
                        )
                    )
                    if fine
                    else station_coarse_packet(
                        {
                            "u": center[0],
                            "v": center[1],
                            "line_angle_deg": float(np.median(line_samples)),
                        },
                        target,
                    )
                )
                if calibrated_camera is not None:
                    from held_station_profile import held_metric_packet
                    packet = held_metric_packet(center, target, calibrated_camera, fine, metric_tenths=metric_tenths)
            except ValueError:
                send("STATION RANGE", MSG_ERROR)
                return False
            print(
                "STATION %s middle ring U=%.2f V=%.2f target=%.1f,%.1f packet=%s"
                % (precision, center[0], center[1], target[0], target[1], packet)
            )
            print(
                "STATION_TIMING precision=%s total_ms=%.0f frames=%d detected=%d capture_ms=%.0f correction_ms=%.0f detect_ms=%.0f"
                % (
                    precision,
                    (time.time() - started) * 1000,
                    frames_read,
                    frames_detected,
                    capture_seconds * 1000,
                    view_seconds * 1000,
                    detect_seconds * 1000,
                ),
                flush=True,
            )
            if calibrated_camera is not None:
                from held_station_profile import held_line_deviation_deg
                angle = held_line_deviation_deg(line_samples, calibrated_camera)
                cameras.station_angle_deviation_deg = angle
                if angle is not None:
                    print('STATION_ANGLE source=jetson deviation_deg=%+.2f' % angle, flush=True)
            send(packet, MSG_POSITION)
            if trace is not None:
                trace.finish("accepted", packet)
            return True

    print("STATION %s middle ring unavailable" % precision)
    send("000000004N" if no_ground_rings else "000000004", MSG_POSITION)
    if trace is not None:
        trace.finish("unavailable")
    # 存图独立后台执行；只先回复但同步存盘仍会阻塞下一请求。
    global _station_failure_writer
    if _station_failure_writer is None:
        _station_failure_writer = StationFailureWriter(save_station_failure)
    _station_failure_writer.submit(
        last_frame,
        dict(
            precision=precision,
            target=list(target),
            frames_read=frames_read,
            frames_detected=frames_detected,
            stable_frames=len(center_samples),
            reason=(
                "no_ground_ring"
                if no_ground_rings
                else ("unstable" if frames_detected else "no_valid_ring")
            ),
            captured_at=time.time(),
        ),
        os.getenv(
            "SWUST_STATION_FAILURE_ARCHIVE",
            str(Path(__file__).resolve().parent / "station_failure_captures"),
        ),
    )
    return False
