"""高级标定与原双相机面板共享任务锁、串口确认及错误提示。"""

import json
import cv2
import numpy as np
from motion_calibration import corners, digest
from station_ring import find_station_center


def frame(panel, role):
    raw, headers = panel.remote("/frame?camera=" + role + "&native=1")
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
    meta = json.loads(headers["X-Frame"])
    expected = panel.advanced.lenses.profile(role)["size"]
    if (
        image is None
        or list(image.shape[1::-1]) != expected
        or meta["size"] != expected
    ):
        raise ValueError("相机原图模式不符；持料三圆要求1920×1080，夹爪1280×960")
    panel.advanced.binding(role, meta)
    return image, meta


def stable_pose(panel):
    pose = panel.motion("query", 0, False)
    if not pose.get("ready") or pose.get("uncertain") or "imu_yaw_deg" not in pose:
        raise ValueError("标定固件未就绪、动作结果未知或IMU无新反馈")
    return pose



def station_pose(panel):
    """三圆相机仅随回转轴运动，不依赖前推/升降软件基准。

    只读查询；NOT READY时另读PWM角，绝不隐式建立基准或移动机构。
    IMU字段由代理在收到有效应答后提供；动作未知仍禁止采样。
    """
    pose = dict(panel.motion("query", 0, False))
    if pose.get("uncertain"):
        raise ValueError("上次动作结果未知，请先核对机构状态")
    if not np.isfinite(pose.get("imu_yaw_deg", float("nan"))):
        raise ValueError("IMU无有效新反馈，请检查陀螺仪连接")
    if "yaw_deg" not in pose:
        servo = panel.motion("servo_query", 0, False)
        if servo.get("uncertain"):
            raise ValueError("回转动作结果未知，请先核对机构状态")
        pose["yaw_deg"] = servo.get("yaw_deg", float("nan"))
    if not np.isfinite(pose["yaw_deg"]) or not 0 <= pose["yaw_deg"] <= 360:
        raise ValueError("无法读取有效回转PWM角")
    return pose


def freeze_context(model):
    """冻结角点必须与同版几何、内参配对；修改草稿后不再接受旧照片。"""
    return digest(
        dict(settings=model.data["settings"], lens=model.lenses.profile("gripper"))
    )


def execute(panel, action, data):
    if action.startswith('local_'):
        from gripper_local_calibration import execute as local_execute
        return local_execute(panel, action[6:], data)
    if action.startswith('workflow_'):
        from calibration_workflow import execute as workflow_execute
        return workflow_execute(panel, action[9:], data)
    m = panel.advanced
    role = data.get("role", "gripper")
    if role not in ("station", "gripper"):
        raise ValueError("相机角色无效")
    if action == "configure":
        m.configure(data["settings"])
    elif action == "evidence":
        m.record_evidence(data["evidence"])
    elif action == "lens_reset":
        m.lenses.reset(role, "lens")
        m.lens_changed(role)
    elif action == "lens_sample":
        image, _ = frame(panel, role)
        m.lenses.add_chess(role, image)
        m.lens_changed(role)
    elif action == "lens_fit":
        m.lenses.fit_lens(role)
        m.lens_changed(role)
    elif action == "hand_capture":
        if data.get("origin_confirmed") is not True:
            raise ValueError("先冻结棋盘，确认绿色0号角点是实测原点，再采集")
        frozen = panel.advanced_frozen
        if (
            frozen is None
            or data.get("frame_id") != frozen["id"]
            or frozen["context"] != freeze_context(m)
        ):
            raise ValueError("冻结样本已失效，请重新拍照")
        # 角点与姿态来自同一次静止采样；不能把当前姿态配给早先图像。
        m.add_hand(
            frozen["corners"],
            frozen["pose"],
            frozen["meta"],
            data.get("validation") is True,
        )
        panel.advanced_frozen = None
    elif action == "hand_freeze":
        import uuid

        before = stable_pose(panel)
        image, meta = frame(panel, "gripper")
        points = corners(image, data.get("reverse") is True)
        after = stable_pose(panel)
        keys = ("push_mm", "lift_mm", "yaw_deg")
        if max(abs(before[k] - after[k]) for k in keys) > 0.1:
            raise ValueError("采样期间机构姿态改变，请停稳")
        pose = [before[k] for k in keys]
        panel.advanced_frozen = dict(
            id=uuid.uuid4().hex,
            corners=points,
            pose=pose,
            meta=meta,
            context=freeze_context(m),
        )
        cv2.drawChessboardCorners(
            image, (9, 6), points.astype(np.float32).reshape(-1, 1, 2), True
        )
        for i in (0, 8, 45):
            xy = tuple(np.rint(points[i]).astype(int))
            cv2.circle(image, xy, 15, (0, 255, 0), 3)
            cv2.putText(image, str(i), xy, cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 3)
        panel.advanced_image = cv2.imencode(".jpg", image)[1].tobytes()
        return dict(
            frame_id=panel.advanced_frozen["id"],
            pose=pose,
            notice="0→8为棋盘X正向，0→45为Y正向；PWM角仅为输出估计，须独立验收",
        )
    elif action in ("held_reference", "held_capture"):
        before = station_pose(panel)
        _, k, d = m.lens("station")
        samples, ids = [], set()
        for _ in range(5):
            image, meta = frame(panel, "station")
            identity = (meta.get("epoch"), meta["sequence"])
            if identity in ids:
                raise ValueError("重复帧，不能增加稳定样本数")
            ids.add(identity)
            corrected = cv2.undistort(image, k, d)
            result = find_station_center(corrected, native_refine=True)
            if (
                result is None
                or result.get("kind", "center") != "center"
                or len(result["circles"]) != 3
            ):
                raise ValueError("需要完整可信的三个圆环")
            samples.append([result["u"], result["v"]])
        after = station_pose(panel)
        if (
            abs(after["yaw_deg"] - before["yaw_deg"]) > 0.1
            or (not (action == "held_capture" and data.get("override_imu") is True)
                and abs((after["imu_yaw_deg"] - before["imu_yaw_deg"] + 180) % 360 - 180) > 0.1)
        ):
            raise ValueError("采样期间角度不稳定")
        if np.max(np.ptp(samples, axis=0)) > 0.5:
            raise ValueError("连续5帧圆心跨度超过0.5工作像素，请停稳/改善成像")
        center = np.median(samples, axis=0).tolist()
        if action == "held_reference":
            m.held_reference(center, before["yaw_deg"], before["imu_yaw_deg"], meta)
        else:
            m.add_held(
                center,
                data["actual_mm"],
                before["yaw_deg"],
                before["imu_yaw_deg"],
                meta,
                data.get("validation") is True,
                override_imu=data.get("override_imu") is True,
            )
            if data.get("override_imu") is True:
                # 人工覆盖仅作用于这次采样；保留原始读数，不伪造零航向。
                m.data["held"][-1]["imu_after_deg"] = after["imu_yaw_deg"]
                m.save()
        return dict(center=center, std_px=np.std(samples, axis=0).tolist())
    elif action == "hand_fit":
        return m.fit_hand()
    elif action == "held_fit":
        return m.fit_held()
    elif action == "export":
        from calibration_workflow import require_mechanical, state, context
        require_mechanical(m)
        if data["kind"] == "dynamic":
            recent=state(m)['trials'][-10:]
            if len(recent)<10 or any(r.get('success') is not True or r['context']!=context(m) for r in recent):
                raise ValueError('请完成当前配置下连续10次单次试抓验收')
        return m.export(data["kind"])
    else:
        raise ValueError("未知高级标定操作")
    return dict(saved=True)
