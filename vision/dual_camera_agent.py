from camera_bindings import CAMERA_SIZES
"""Jetson 标定端点：按请求选择相机，并通过 G 协议执行标定指令。

相机和串口按需打开；运动前确认 DUAL CAM V1 固件并独占串口事务。
动作超时不能自动重发，因为“没有应答”不等于“电机没有执行”。
"""

import argparse
import json
import os
import re
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from pathlib import Path
from urllib.parse import urlparse, parse_qs
import cv2
from camera_bindings import STATION_CAMERA, GRIPPER_CAMERA
from station_motion_bridge import LatestCamera

DEVICES = dict(
    station=STATION_CAMERA,
    gripper=GRIPPER_CAMERA,
)


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    # 兼容 Jetson 的 Python 3.6，该版本尚未提供标准 ThreadingHTTPServer。
    daemon_threads = True
    allow_reuse_address = True


class Agent:
    def __init__(self, port="/dev/ttyUSB0"):
        self.camera = None
        self.role = None
        self.camera_lock = threading.RLock()
        self.serial_lock = threading.Lock()
        self.port_path = port
        self.port = None
        self.seq = 0
        self.uncertain = False
        self.trial_cancel = threading.Event()

    def frame(self, role, preview=False, native=False):
        if role not in DEVICES:
            raise ValueError("camera")
        with self.camera_lock:
            size = CAMERA_SIZES[role]
            key = (role, size)
            if self.role != key:
                if self.camera:
                    self.camera.close()
                self.camera = LatestCamera(DEVICES[role], size)
                self.role = key
                self.epoch = uuid.uuid4().hex
                with self.camera.condition:
                    if not self.camera.condition.wait_for(
                        lambda: self.camera.seq >= 12, timeout=8
                    ):
                        raise ValueError("CAMERA WARMUP")
            frame, seq = self.camera.fresh(self.camera.seq)
            actual_size = (frame.shape[1], frame.shape[0])
            if not preview and actual_size != size:
                raise ValueError("相机实际分辨率%s与请求%s不一致，不能用于当前标定" % (actual_size, size))
            if preview:
                frame = cv2.resize(frame, (960, int(actual_size[1]*960/actual_size[0])), interpolation=cv2.INTER_AREA)
            ok, data = cv2.imencode(
                ".jpg" if preview else ".png",
                frame,
                (
                    [cv2.IMWRITE_JPEG_QUALITY, 80]
                    if preview
                    else [cv2.IMWRITE_PNG_COMPRESSION, 1]
                ),
            )
            if not ok:
                raise ValueError("encode")
            node = os.path.basename(os.path.realpath(DEVICES[role]))
            name = Path("/sys/class/video4linux/" + node + "/name")
            return data.tobytes(), dict(
                sequence=seq,
                role=role,
                size=list(actual_size),
                epoch=self.epoch,
                device=DEVICES[role],
                card=name.read_text().strip() if name.exists() else node,
            )

    def exchange(self, operation, value, timeout=25, observer=None):
        """发送一个带序号的事务，只接受同序号应答；调用方须持有串口锁。"""
        if self.port is None:
            import serial

            self.port = serial.Serial(self.port_path, 115200, timeout=0.1, exclusive=True)
        self.seq = (self.seq + 1) % 100
        prefix = "%02d" % self.seq
        payload = ("%s%s%+04d" % (prefix, operation, value)).encode().ljust(15, b"\0")
        checksum = ord("G")
        for b in payload:
            checksum ^= b
        self.port.reset_input_buffer()
        self.port.write(bytes([255, ord("G")]) + payload + bytes([checksum, 254]))
        self.port.flush()
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if observer:
                observer(None)
            buf.extend(self.port.read(64))
            while buf:
                if observer and buf[0] == ord('#'):
                    end = buf.find(b'\n')
                    if end < 0:
                        if len(buf) > 512:
                            raise ValueError("动态遥测行过长")
                        break
                    observer(bytes(buf[:end]).decode('ascii').strip())
                    del buf[:end+1]
                    continue
                if buf[0] != 255:
                    del buf[0]
                    continue
                if len(buf) < 19:
                    break
                f = bytes(buf[:19])
                check = 0
                for b in f[1:17]:
                    check ^= b
                if f[-1] != 254 or f[-2] != check:
                    del buf[0]
                    continue
                del buf[:19]
                result = f[2:17].split(b"\0", 1)[0].decode("ascii", "replace")
                if f[1] == ord("G") and result.startswith(prefix):
                    return result[2:]
        if operation not in ("Q", "V", "I", "H", "q") and not (operation == 'e' and value == 0):
            self.uncertain = True
        raise ValueError("标定固件未应答；动作状态未知，未自动重试。请检查固件/串口。")

    def pose(self):
        version = self.exchange("Q", 0, 4)
        if version != "DUAL CAM V1":
            raise ValueError("请烧录DualCameraCalibration.hex；当前固件：" + version)
        raw = self.exchange("V", 0)
        precise = self.exchange("V", 2)
        yaw = self.exchange("I", 0)
        result = dict(
            version=version,
            ready=raw != "NOT READY",
            uncertain=self.uncertain,
            raw=raw,
            imu=yaw,
        )
        if re.fullmatch(r"Y[+-]\d{4}", yaw):
            result["imu_yaw_deg"] = int(yaw[1:]) / 10
        m = re.fullmatch(r"P([+-]\d{3})L(\d{3})Y(\d{3})", raw)
        n = re.fullmatch(r"T([+-]\d{4})A(\d{4})", precise)
        if m and n:
            result.update(
                push_mm=int(n[1]) / 10,
                lift_mm=int(m[2]),
                yaw_deg=int(n[2]) / 10,
                pose_source="推杆/升降为主控累计量；旋转为PWM输出，非外部实测",
            )
        return result

    def servo_installation(self, action, value, confirmed):
        """调用方持有串口锁；独立读取回转PWM，不依赖准备位、IMU或相机。"""
        if self.exchange("Q", 0, 4) != "DUAL CAM V1":
            raise ValueError("请编译烧录当前统一标定源码")
        def read():
            raw = self.exchange("q", 0, 4)
            match = re.fullmatch(r"W(\d{4})A(\d{4})", raw)
            if not match:
                raise ValueError("固件不支持回转独立调试，请更新标定固件")
            return dict(servo_installation=True, pwm_us=int(match[1]),
                        yaw_deg=int(match[2])/10, uncertain=self.uncertain,
                        pose_source="PWM输出估计，非机械角度反馈", ready=False)
        pose = read()
        if action == "servo_query":
            return pose
        if self.uncertain:
            raise ValueError("上次动作状态未知，先核对实物并恢复会话")
        if not confirmed:
            raise ValueError("先确认回转路径无干涉")
        if action == 'servo_preset':
            if isinstance(value, bool) or value not in (1, 2, 3):
                raise ValueError('常用位置编号只能为1、2、3')
            try:
                status = self.exchange('w', int(value))
                if status != 'DONE':
                    raise ValueError('常用位置未完成：'+status+'；RANGE可能为旧固件或机构忙')
                return read()
            except Exception:
                if locals().get('status') not in ('RANGE', 'YAW LOCKED'):
                    self.uncertain = True
                raise
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not (-5 <= value <= 5) or value == 0:
            raise ValueError("每次点动±0.1～5°")
        number = round(value*10)
        if abs(number-value*10)>1e-6 or not 0<=pose['yaw_deg']+value<=360:
            raise ValueError("角度超出0～360°或步进不是0.1°的倍数")
        status = self.exchange("j", number)
        if status != "DONE":
            if status != "RANGE":
                self.uncertain = True
            raise ValueError("回转未确认完成："+status)
        try:
            return read()
        except Exception:
            self.uncertain = True
            raise

    def independent_lift(self, action, value, confirmed):
        """调用方持有串口锁。独立升降基准不使整臂ready，也不改写前推。"""
        if self.exchange('Q', 0, 4) != 'DUAL CAM V1':
            raise ValueError('请烧录统一标定源码')
        def read():
            raw = self.exchange('e', 0, 4)
            match = re.fullmatch(r'L(\d{3})', raw)
            if raw != 'LIFT UNSET' and not match:
                raise ValueError('固件尚不支持独立升降，请重新编译烧录')
            return dict(ready=False, lift_ready=bool(match),
                        lift_mm=int(match[1]) if match else None,
                        uncertain=self.uncertain,
                        pose_source='人工最高位基准及主控累计下降量，非实测位置反馈')
        state = read()
        if action == 'lift_query':
            return state
        if self.uncertain:
            raise ValueError('上次动作状态未知，先核对实物，不自动重试')
        if confirmed is not True:
            raise ValueError('请确认最高位或本次升降空间')
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError('升降数值无效')
        if action == 'lift_home':
            if value != 0:
                raise ValueError('最高位基准只能为0')
            op, target = 'e', 1
        else:
            if not state['lift_ready']:
                raise ValueError('先确认升降最高位')
            if not 0 <= value <= 135 or value != int(value) or abs(value-state['lift_mm']) > 10:
                raise ValueError('升降绝对值0～135 mm，每次变化不超过10 mm')
            op, target = 'l', int(value)
        status = self.exchange(op, target)
        if status != 'DONE':
            if status != 'RANGE':
                self.uncertain = True
            raise ValueError('独立升降未完成：'+status)
        result = read()
        if not result['lift_ready'] or result['lift_mm'] != (0 if action == 'lift_home' else target):
            self.uncertain = True
            raise ValueError('升降坐标读回不一致，请核对实物')
        return result

    def installation_axes(self, action, value, confirmed):
        """独立前推/开合标定；调用方持锁，失败不重发，不伪造实际反馈。"""
        import math
        if self.exchange('Q', 0, 4) != 'DUAL CAM V1':
            raise ValueError('请编译烧录当前统一标定源码')
        push = action.startswith('push_')
        def read():
            raw = self.exchange('u' if push else 'c', 0, 4)
            if push:
                match = re.fullmatch(r'P(\d{4})', raw)
                if raw != 'PUSH UNSET' and not match:
                    raise ValueError('固件尚不支持独立前推，请重新编译烧录')
                return dict(push_ready=bool(match), push_mm=int(match[1])/10 if match else None,
                            uncertain=self.uncertain, ready=False, pose_source='人工基准与主控累计量，非编码器实测')
            match = re.fullmatch(r'W(\d{4})A(\d{4})', raw)
            if not match or not 500 <= int(match[1]) <= 2500 or not 0 <= int(match[2]) <= 2700:
                raise ValueError('固件尚不支持夹爪调角或PWM无效，请检查当前标定源码')
            return dict(grip_deg=int(match[2])/10, pwm_us=int(match[1]), uncertain=self.uncertain,
                        ready=False, pose_source='夹爪PWM输出换算，非实测角度或夹紧确认')
        state = read()
        if action.endswith('_query'):
            return state
        if self.uncertain or confirmed is not True:
            raise ValueError('先确认动作状态和本次机构空间；采用基准须实测当前位置')
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError('请输入有限数值')
        if action == 'push_adopt':
            if value != int(value) or not 0 <= value <= 999:
                raise ValueError('实测前推基准填非负整毫米（协议最多999）；不移动、不自动回零')
            op, number, expected = 'k', int(value), value
        else:
            number = round(value*10)
            limit = 200 if push else 50  # 前推粗调20mm，夹爪仍限制5度。
            if not 0 < abs(number) <= limit or abs(number-value*10) > 1e-6:
                raise ValueError('前推每次±0.1～20mm，夹爪每次±0.1～5度')
            if push and not state['push_ready']:
                raise ValueError('先实测当前前推位置并采用基准')
            expected = state['push_mm' if push else 'grip_deg'] + value
            if not 0 <= expected <= (999.9 if push else 270):
                raise ValueError('前推坐标超出协议表示范围0～999.9mm' if push else '夹爪目标超出软件范围')
            op = 'g' if push else 'v'
        try:
            status = self.exchange(op, number)
            if status != 'DONE':
                if status == 'RANGE':
                    raise ValueError('主控拒绝动作：范围或机构忙，请重新读取状态')
                self.uncertain = True
                raise ValueError('动作未确认完成：'+status)
            result = read()
            actual = result['push_mm' if push else 'grip_deg']
            if actual is None or abs(actual-expected) > (0.11 if push else 0.25):
                raise ValueError('指令读回不一致，请核对实物')
            return result
        except Exception:
            # 明确RANGE表示未执行，其余异常都不能自动叠加下一步。
            if locals().get('status') != 'RANGE':
                self.uncertain = True
            raise

    def motion(self, action, value=0, confirmed=False):
        """唯一的标定运动入口：校验固件、确认状态、单位及范围后发送一次。"""
        if not self.serial_lock.acquire(False):
            raise ValueError("已有指令执行中")
        try:
            if action in ('push_query', 'push_adopt', 'push_jog', 'grip_query', 'grip_jog'):
                return self.installation_axes(action, value, confirmed)
            if action in ('lift_query', 'lift_home', 'lift_only'):
                return self.independent_lift(action, value, confirmed)
            if action in ("servo_query", "servo_jog", "servo_preset"):
                return self.servo_installation(action, value, confirmed)
            pose = self.pose()
            if action == "query":
                return pose
            if action == "recover":
                if not confirmed:
                    raise ValueError("先人工确认机构停稳、位置与读回一致")
                self.uncertain = False
                pose["uncertain"] = False
                return pose
            if self.uncertain:
                raise ValueError(
                    "上次动作未确认，请人工核对并重启标定会话，禁止继续叠加移动"
                )
            if not confirmed:
                raise ValueError("请确认现场空间及机械基准后再发送动作")
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("动作数值无效")
            if action in ("forward", "lateral"):
                if value != int(value) or not 0 < abs(value) <= 20:
                    raise ValueError("底盘每次±1～20 mm")
                op, number = ("X" if action == "forward" else "Y"), int(value)
            elif action == "chassis_yaw":
                number = round(value * 10)
                if abs(number - value * 10) > 1e-6 or not 0 < abs(number) <= 50:
                    raise ValueError("底盘角度每次±0.1～5°")
                op = "W"
            elif action in ("push", "arm_yaw"):
                number = round(value * 10)
                if not pose.get("ready"):
                    raise ValueError("先建立准备位")
                if abs(number - value * 10) > 1e-6 or not 0 < abs(number) <= 50:
                    raise ValueError("每次±0.1～5 mm/°")
                op = "f" if action == "push" else "r"
            elif action == "lift":
                if not pose.get("ready"):
                    raise ValueError("先建立准备位")
                if (
                    value != int(value)
                    or not 0 <= value <= 135
                    or abs(value - pose["lift_mm"]) > 10
                ):
                    raise ValueError("升降绝对值0～135 mm，每次变化不超过10 mm")
                op, number = "D", int(value)
            elif action == "tray_index":
                if value not in (1,2,3) or not pose.get("ready") or pose["lift_mm"] != 0 or pose["push_mm"] > 10:
                    raise ValueError("料盘分度前须抬起并收臂至10mm内")
                op, number = "J", int(value)
            elif action in ("prepare", "open", "close"):
                if action == "close" and not pose.get("ready"):
                    raise ValueError("先建立准备位")
                op, number = dict(prepare="P", open="O", close="C")[action], 0
            else:
                raise ValueError("不支持的标定动作")
            status = self.exchange(op, number)
            if status != "DONE":
                if status not in ("RANGE", "NOT READY", "ARM NOT SAFE"):
                    self.uncertain = True
                raise ValueError("主控未执行成功：" + status)
            return self.pose()
        finally:
            self.serial_lock.release()

    def move_pose(self, target, confirmed):
        """抬升→收臂→回转→伸出→下降；使用G协议整段指令，保留握爪状态。"""
        from calibration_trial import move_pose
        return move_pose(self, target, confirmed)

    def trial(self, config, color, confirmed):
        from calibration_trial import run_trial
        return run_trial(self, config, color, confirmed)

    def close(self):
        if self.camera:
            self.camera.close()
        if self.port:
            self.port.close()


def serve(host, port, token, agent):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, data, kind="application/json", headers=None):
            if not isinstance(data, bytes):
                data = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            for k, v in (headers or {}).items():
                self.send_header(k, str(v))
            self.end_headers()
            self.wfile.write(data)

        def authorized(self):
            return self.headers.get("Authorization") == "Bearer " + token

        def do_GET(self):
            if not self.authorized():
                self.send(403, {})
                return
            try:
                path = urlparse(self.path)
                if path.path == "/health":
                    self.send(200, dict(version="dual-agent-v1", devices=DEVICES,
                                        baud=115200, capabilities=['native-camera-v1', 'pose-transaction-v1','single-trial-v1','placement-pose-v1','measured-baseline-v1']))
                    return
                if path.path != "/frame":
                    self.send(404, {})
                    return
                q = parse_qs(path.query)
                preview = q.get("preview", ["0"])[0] == "1"
                data, meta = agent.frame(q.get("camera", ["station"])[0], preview,
                                        q.get('native', ['0'])[0] == '1')
                self.send(
                    200,
                    data,
                    "image/jpeg" if preview else "image/png",
                    {"X-Frame": json.dumps(meta)},
                )
            except Exception as exc:
                self.send(409, dict(error=str(exc)))

        def do_POST(self):
            if not self.authorized():
                self.send(403, {})
                return
            try:
                size = int(self.headers.get("Content-Length", 0))
                if self.path not in ("/motion", "/pose", "/trial", "/cancel", "/baseline") or not 0 < size <= 262144:
                    raise ValueError("request")
                d = json.loads(self.rfile.read(size))
                if self.path == "/cancel":
                    agent.trial_cancel.set()
                    result = dict(cancel_requested=True)
                elif self.path == "/trial":
                    result = agent.trial(d["config"], d["color"], d.get("confirmed") is True)
                elif self.path == "/baseline":
                    from calibration_trial import baseline
                    result = baseline(agent, d['push'], d['lift'], d.get('confirmed') is True)
                elif self.path == "/pose":
                    result = agent.move_pose(d["target"], d.get("confirmed") is True)
                else:
                    result = agent.motion(d["action"], d.get("value", 0), d.get("confirmed") is True)
                self.send(200, result)
            except Exception as exc:
                self.send(409, dict(error=str(exc)))

    server = ThreadingHTTPServer((host, port), Handler)
    try:
        server.serve_forever()
    finally:
        agent.close()
        server.server_close()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--token-file", type=Path, required=True)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=18980)
    a = p.parse_args()
    serve(a.host, a.port, a.token_file.read_text().strip(), Agent())
