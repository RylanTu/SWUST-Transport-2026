"""串行执行V7放置命令，支持取消后续动作与读取实际姿态。"""

import copy
import math
import re
import subprocess
import threading
import time
import serial
from mechanical_calibration_client import request
from height_grasp import PUSH_MAX_MM
from placement_alignment import respond_station


def tenth(value, label):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(label + "必须是有限数值")
    scaled = round(value * 10)
    if abs(value * 10 - scaled) > 1e-6:
        raise ValueError(label + "最多支持1位小数（0.1单位）")
    return int(scaled)


def push_commands(current, target, precise):
    if precise:
        now = tenth(current, "当前推出量")
        end = tenth(target, "目标推出量")
        result = []
        while now != end:
            step = max(-50, min(50, end - now))
            result.append(("f", step))
            now += step
        return result
    if target != int(target):
        raise ValueError("小数推出动作需要 RAW GRAB V7 固件")
    now = int(current)
    end = int(target)
    result = []
    while now != end:
        step = max(-5, min(5, end - now))
        result.append(("F", step))
        now += step
    return result


def yaw_commands(current, target, precise):
    if precise:
        now = tenth(current, "当前角度")
        end = tenth(target, "目标角度")
        result = []
        if abs(end - now) <= 50:
            if end != now:
                result.append(("r", end - now))
            return result
        whole = int(round(target))
        # 旋转查询以PWM实际角度为准，可能与整数目标略有差异，每步保留1°余量。

        while abs(whole * 10 - now) > 40:
            next_angle = (
                min(whole, math.floor(now / 10 + 4))
                if whole * 10 > now
                else max(whole, math.ceil(now / 10 - 4))
            )
            result.append(("R", next_angle))
            now = next_angle * 10
        if now != whole * 10:
            result.append(("R", whole))
            now = whole * 10
        if now != end:
            result.append(("r", end - now))
        return result
    if target != int(target):
        raise ValueError("小数旋转动作需要 RAW GRAB V7 固件")
    now = int(current)
    end = int(target)
    result = []
    while now != end:
        now += max(-5, min(5, end - now))
        result.append(("R", now))
    return result


def uart_users(path):
    result = subprocess.run(
        ["fuser", path], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL
    )
    return [
        int(pid)
        for pid in result.stdout.split()
        if pid.isdigit() and int(pid) != os.getpid()
    ]


class MotionPanel:
    def start_job(self, action, value=None):
        allowed = (
            "placement_push_to",
            "placement_lift_to",
            "placement_yaw_to",
            "station_align",
            "query",
            "push_to",
            "lift_to",
            "yaw_to",
            "prepare",
            "open",
            "close",
            "tray_index",
        )
        if action not in allowed:
            raise ValueError("动作无效")
        if action in ("placement_lift_to", "lift_to"):
            if (
                isinstance(value, bool)
                or not isinstance(value, int)
                or not 0 <= value <= 135
            ):
                raise ValueError("升降须为0～135整数毫米")
        elif action in ("placement_push_to", "push_to", "placement_yaw_to", "yaw_to"):
            tenth(value, "动作目标")
            low, high = (1, PUSH_MAX_MM) if "push" in action else (0, 360)
            if not low <= value <= high:
                raise ValueError("动作目标超出范围")
        elif action in ("station_align", "tray_index"):
            valid = (0, 1, 2) if action == "station_align" else (1, 2, 3)
            if (
                isinstance(value, bool)
                or not isinstance(value, int)
                or value not in valid
            ):
                raise ValueError("工位编号无效")
        if not self.motion_lock.acquire(False):
            raise ValueError("已有动作执行中")
        with self.lock:
            if self.state["uncertain"] and action != "query":
                self.motion_lock.release()
                raise ValueError("姿态不确定，请先查询主控")
            self.state.update(busy=True, job=action, error=None)
        self.cancel.clear()
        threading.Thread(
            target=self.job_worker, args=(action, value), daemon=True
        ).start()

    def read_raw_v6_pose(self, port, sequence, version="RAW GRAB V6"):
        pose = request(port, sequence, "V", 0)
        pwm = request(port, sequence + 1, "V", 1)
        pwm_match = re.fullmatch(r"W(\d{4})Y(\d{3})", pwm)
        if not pwm_match:
            raise ValueError("机械臂旋转PWM应答无效：" + pwm)
        compare, yaw = map(int, pwm_match.groups())
        if version == "RAW GRAB V7":
            precise = request(port, sequence + 2, "V", 2)
            precise_match = re.fullmatch(r"T([+-]\d{4})A(\d{4})", precise)
            if not precise_match:
                raise ValueError("机械臂小数姿态应答无效：" + precise)
            precise_push, precise_yaw = map(int, precise_match.groups())
        if pose == "NOT READY":
            with self.lock:
                self.state.update(
                    push_mm=None,
                    lift_mm=None,
                    yaw_deg=yaw,
                    arm_yaw_pwm=compare,
                    pose_ready=False,
                    pose_source="主控PWM/尚未准备",
                    uncertain=False,
                )
            self.event(
                "机械臂尚未建立准备位；旋转PWM=%d，换算角度=%d°" % (compare, yaw)
            )
            return sequence + (3 if version == "RAW GRAB V7" else 2)
        match = re.fullmatch(r"P([+-]\d{3})L(\d{3})Y(\d{3})", pose)
        if not match:
            raise ValueError("机械臂姿态应答无效：" + pose)
        push, lift, pose_yaw = map(int, match.groups())
        if pose_yaw != yaw:
            raise ValueError("机械臂姿态与PWM角度不一致")
        if version == "RAW GRAB V7":
            if abs(push - precise_push / 10) > 0.6 or abs(yaw - precise_yaw / 10) > 0.6:
                raise ValueError("整数姿态与高精度PWM回报不一致")
            push = precise_push / 10.0
            yaw = precise_yaw / 10.0
        with self.lock:
            self.state.update(
                push_mm=push,
                lift_mm=lift,
                yaw_deg=yaw,
                arm_yaw_pwm=compare,
                pose_ready=True,
                pose_source="主控回报",
                uncertain=False,
            )
        self.event(
            "机械臂姿态：推出%.1f mm，升降%d mm，旋转PWM=%d → %.1f°"
            % (push, lift, compare, yaw)
        )
        return sequence + (3 if version == "RAW GRAB V7" else 2)

    def job_worker(self, action, value):
        try:
            users = uart_users(self.port)
            if users:
                raise ValueError("串口被正式视觉占用：" + users)
            with serial.Serial(self.port, 9600, timeout=0.1, exclusive=True) as port:
                import fcntl, termios

                fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
                port.reset_input_buffer()
                version = request(port, 0, "Q", 0)
                if version != "RAW GRAB V7":
                    raise ValueError("请烧录放置标定固件；当前：" + version)
                with self.lock:
                    self.state["version"] = version
                sequence_start = self.read_raw_v6_pose(port, 1, version)
                if action == "query":
                    return
                if action.startswith("placement_"):
                    with self.lock:
                        pose = copy.deepcopy(self.state)
                        settings = dict(self.settings)
                    field = {
                        "placement_lift_to": "lift_mm",
                        "placement_push_to": "push_mm",
                        "placement_yaw_to": "yaw_deg",
                    }[action]
                    if (
                        pose["pose_ready"]
                        and pose[field] is not None
                        and abs(pose[field] - value) < 0.05
                    ):
                        self.event("放置标定%s已到位，跳过重复指令" % field)
                        return
                    self.event("检查正常速度指令支持：E -1")
                    if (
                        version != "RAW GRAB V7"
                        or request(port, sequence_start, "E", -1) != "BULK V1"
                    ):
                        raise ValueError(
                            "正常速度放置动作需要烧录新增 BULK V1 指令的标定固件"
                        )
                    if not pose["pose_ready"]:
                        raise ValueError("先建立机械臂准备位")
                    if (
                        action == "placement_lift_to"
                        and value > settings["lift_max_mm"]
                    ):
                        raise ValueError("升降目标超出当前软件上限")
                    if action == "placement_yaw_to" and (
                        pose["lift_mm"] >= 25 or pose["push_mm"] > 10
                    ):
                        raise ValueError("整段旋转前须抬至25mm以下并收臂至10mm内")
                    if (
                        action == "placement_push_to"
                        and not settings["ready_push_mm"] - settings["push_limit_mm"]
                        <= value
                        <= settings["ready_push_mm"] + settings["push_limit_mm"]
                    ):
                        raise ValueError("推出目标超出当前软范围")
                    commands = []
                    if action == "placement_lift_to":
                        commands = [("M", value)]
                    else:
                        whole, fraction = divmod(tenth(value, "目标"), 10)
                        commands = [
                            ("E", fraction),
                            ("N" if action == "placement_push_to" else "Z", whole),
                        ]
                    for seq, (op, number) in enumerate(commands, sequence_start + 1):
                        if self.cancel.is_set():
                            return
                        self.event("发送正常速度指令：%s %s" % (op, number))
                        try:
                            result = request(port, seq, op, number)
                        except TimeoutError:
                            with self.lock:
                                self.state.update(uncertain=True, pose_ready=False)
                            raise
                        if result != "DONE":
                            with self.lock:
                                self.state.update(uncertain=True, pose_ready=False)
                            raise ValueError("正常速度动作未完成：" + result)
                    self.read_raw_v6_pose(
                        port, sequence_start + 1 + len(commands), version
                    )
                    self.event("放置标定整段动作完成，使用正式速度")
                    return
                if action == "station_align":
                    if (
                        version != "RAW GRAB V7"
                        or request(port, sequence_start, "K", 0) != "STATION V1"
                    ):
                        raise ValueError(
                            "三圆对正需要重新烧录新增 K 指令的 RAW GRAB V7 固件"
                        )
                    if value == 0:
                        return
                    with self.lock:
                        pose = copy.deepcopy(self.state)
                        target = (self.settings["center_u"], self.settings["center_v"])
                    if (
                        not pose["pose_ready"]
                        or pose["lift_mm"] != 0
                        or pose["push_mm"] > 10
                    ):
                        raise ValueError("三圆对正前请抬起夹爪并收臂至10mm内")
                    if not self.camera_thread or not self.camera_thread.is_alive():
                        raise ValueError("三圆对正需要先开启实时相机")
                    config = self.workflow.snapshot()["height_grasp"]

                    def get_frame(previous):
                        with self.lock:
                            if (
                                self.native_frame is None
                                or self.native_sequence == previous
                            ):
                                return None
                            return (
                                self.native_frame.copy(),
                                self.native_sequence,
                                self.native_at,
                            )

                    def on_command(stream, command):
                        result = respond_station(
                            stream, command, get_frame, config, target, self.cancel
                        )
                        self.event(
                            "三圆%s识别：%s"
                            % (
                                "细定位" if command in ("8", "0") else "连线与粗定位",
                                (
                                    "未检出稳定圆心"
                                    if result is None
                                    else "U=%.1f V=%.1f" % (result["u"], result["v"])
                                ),
                            )
                        )

                    result = request(
                        port,
                        sequence_start + 1,
                        "K",
                        value,
                        timeout=110,
                        on_command=on_command,
                    )
                    with self.lock:
                        self.state["station_alignment"] = result
                    if result != "ALIGN OK":
                        raise ValueError("三圆未对正：" + result + "；可在当前位置重试")
                    self.event("三圆对正完成，使用正式流程速度；可继续转盘取料和试放")
                    return
                with self.lock:
                    pose = copy.deepcopy(self.state)
                    settings = dict(self.settings)
                if action == "tray_index":
                    if version != "RAW GRAB V7":
                        raise ValueError("转盘标定点动需要新 RAW GRAB V7 标定固件")
                    if (
                        not pose["pose_ready"]
                        or pose["lift_mm"] != 0
                        or pose["push_mm"] > 10
                    ):
                        raise ValueError(
                            "转盘只能在机械臂升降0mm且滑台收回到10mm内时转动"
                        )
                    try:
                        result = request(port, sequence_start, "J", value)
                    except TimeoutError:
                        with self.lock:
                            self.state.update(uncertain=True, pose_ready=False)
                        raise
                    self.event("转盘槽位%d → %s" % (value, result))
                    if result != "DONE":
                        with self.lock:
                            self.state.update(uncertain=True, pose_ready=False)
                        raise ValueError("转盘未完成移动：" + result)
                    self.read_raw_v6_pose(port, sequence_start + 1, version)
                    return
                if not pose["pose_ready"] and action not in ("prepare", "open"):
                    raise ValueError("请先建立准备位")
                if action == "push_to":
                    commands = push_commands(pose["push_mm"], value, True)
                elif action == "yaw_to":
                    commands = yaw_commands(pose["yaw_deg"], value, True)
                elif action == "lift_to":
                    current = pose["lift_mm"]
                    commands = []
                    while current != value:
                        current += max(-10, min(10, value - current))
                        commands.append(("D", current))
                else:
                    commands = [
                        ({"prepare": "P", "open": "O", "close": "C"}[action], 0)
                    ]
                if sequence_start + len(commands) + 3 > 100:
                    raise ValueError("单次微调距离过大，请使用整段对位")
                for seq, (op, number) in enumerate(commands, sequence_start):
                    if self.cancel.is_set():
                        return
                    result = request(port, seq, op, number)
                    if result != "DONE":
                        raise ValueError("主控拒绝动作：" + result)
                    with self.lock:
                        if op in ("O", "C"):
                            self.state["claw"] = "开爪" if op == "O" else "闭爪"
                self.read_raw_v6_pose(port, sequence_start + len(commands), version)
                self.event("动作完成，已回读主控实际姿态")
        except Exception as exc:
            with self.lock:
                self.state.update(error=str(exc), uncertain=True, pose_ready=False)
            self.event("动作未继续：" + str(exc))
        finally:
            with self.lock:
                self.state.update(busy=False, job=None)
            self.motion_lock.release()
