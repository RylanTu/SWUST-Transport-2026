"""Jetson串口服务入口，分派扫码、物块和工位定位；导入不打开设备，运动仍由STM32控制。"""

import os
import sys
import time
import subprocess
from pathlib import Path
import cv2
from recognition import (
    COLOR_CALIBRATION,
    KINDS,
    RecognitionError,
    scan_camera,
    archive_result,
    make_frame,
)
from vision_capture import Cameras
from vision_protocol import VisionSerial, MSG_TASK, MSG_POSITION, MSG_STATUS, MSG_ERROR
from vision_qr import MovingTaskScanner
from vision_targets import run_height_grasp_target, run_station_center
from vision_color_maintenance import handle_color_calibration


class VisionService:
    def __init__(self, serial_port, cameras=None, scanner=None):
        self.serial = VisionSerial(serial_port)
        self.cameras = cameras if cameras is not None else Cameras()
        self.scanner = scanner if scanner is not None else MovingTaskScanner()
        self.running = True
        self.paused = False
        self.task = None
        self.task_requested = False
        self.task_retries = 0
        self.last_command_time = time.monotonic()
        self.last_calibration_request = None
        self.last_calibration_reply = None
        self.dynamic = None
        self.held_station = None

    def start_task_scan(self):
        if not self.scanner.running():
            self.scanner.start(self.cameras.take_task())

    def deliver_task_if_ready(self):
        if not self.task_requested:
            return
        value, error = self.scanner.snapshot()
        if value is not None:
            self.task = value
            self.serial.send(value, MSG_TASK)
            self.task_requested = False
        elif error is not None and not self.scanner.running():
            if self.task_retries < 1:
                self.task_retries += 1
                self.start_task_scan()
            else:
                self.serial.send(error, MSG_ERROR)
                self.task_requested = False

    def locate_material(self, command):
        if self.task is None:
            raise RecognitionError("TASK NOT READY")
        index = ord(command) - ord("j")
        # 任务格式为颜色+槽位+颜色+槽位；第二批颜色从索引8开始。
        task_index = index if index < 3 else index + 5
        print("RAW waiting:", command, flush=True)
        run_height_grasp_target(self.cameras, self.serial.send, self.task[task_index])

    def recognize(self, command):
        self.cameras.close_positioning()
        roi_text = os.getenv("SWUST_RECOGNITION_ROI", "")
        roi = tuple(int(v) for v in roi_text.split(",")) if roi_text else None
        if roi is not None and len(roi) != 4:
            raise RecognitionError("ROI ERROR")
        camera = os.getenv("SWUST_RECOGNITION_CAMERA", "/dev/video1")
        found, frame = scan_camera(
            command,
            int(camera) if camera.isdigit() else camera,
            roi,
            model_config=os.getenv("SWUST_3D_MODEL_CONFIG"),
            language=os.getenv("SWUST_OCR_LANGUAGE", "eng+chi_sim"),
        )
        archive_result(
            found,
            frame,
            os.getenv(
                "SWUST_RECOGNITION_ARCHIVE",
                str(Path(__file__).resolve().parent / "recognition_runs"),
            ),
        )
        self.serial.port.write(make_frame(command, found["value"]))

    def handle_command(self, command):
        command = command.strip()
        # 动态扫码路线测试复用正式服务，但不接受抓放、标定或定位命令。
        if os.getenv('SWUST_QR_ONLY') == '1' and command not in ('h', 'q', '1', 'end'):
            return
        self.last_command_time = time.monotonic()
        print("接收到:", command, flush=True)
        try:
            if command.startswith('~VRST:'):
                sequence = vision_restart_sequence(command)
                if sequence is None or sequence == getattr(self, 'restart_sequence', None):
                    return
                self.restart_sequence = sequence
                self.close()
                time.sleep(20)
                os.execl(sys.executable, sys.executable, *sys.argv)
                return
            if self.dynamic is not None and self.dynamic.reader is not None and not command.startswith(('#D,', '#X,', '#A,', '#T,')):
                self.dynamic.cancel()
            if command.startswith("#H,"):
                from held_station_profile import load_held_station
                self.held_station = None
                parts = command.split(',')
                self.station_refinement = 'edge'
                self.station_metric_tenths = False
                if (len(parts) not in (3, 4, 5, 6) or
                    (len(parts) >= 4 and parts[3] != 'M') or
                    (len(parts) >= 5 and parts[4] not in ('E', 'P')) or
                    (len(parts) == 6 and parts[5] != 'D')):
                    raise ValueError('HELD REQUEST')
                _, token, yaw = parts[:3]
                manual = len(parts) >= 4 and os.getenv('SWUST_MOTION_STATION_TEST') == '1'
                self.held_station = load_held_station(float(yaw), allow_manual=manual)
                self.station_refinement = 'polar' if len(parts) >= 5 and parts[4] == 'P' else 'edge'
                self.station_metric_tenths = len(parts) == 6
                self.serial.send('H'+token, MSG_STATUS)
            elif command.startswith("#"):
                if self.dynamic is None:
                    from dynamic_pick_service import DynamicPickService
                    # 独立试抓许可，不把未完成的捕获/高度验收写成正式通过。
                    self.dynamic = DynamicPickService(self.cameras, self.serial.port,
                        calibration_trial=os.getenv('SWUST_RAW_PICK_TRIAL') == '1')
                self.dynamic.handle(command)
            elif command.startswith("~"):
                if command != self.last_calibration_request:
                    reply = handle_color_calibration(self.cameras, command)
                    if reply is not None:
                        self.last_calibration_request = command
                        self.last_calibration_reply = reply
                else:
                    reply = self.last_calibration_reply
                if reply is not None:
                    self.serial.port.write(reply)
            elif command == "!":
                self.reboot_jetson()
            elif command == "h":
                self.serial.send("ready", MSG_STATUS)
            elif command == "q":
                self.task_retries = 0
                self.start_task_scan()
            elif command == "g":
                self.scanner.close()
                self.cameras.close()
                self.serial.send("RAW PAUSED", MSG_STATUS)
                self.serial.port.flush()
                self.serial.port.close()
                self.paused = True
            elif command == "p":
                if not COLOR_CALIBRATION.active:
                    try:
                        self.cameras.material()
                    except (
                        RecognitionError,
                        OSError,
                        ValueError,
                        TypeError,
                        cv2.error,
                    ) as exc:
                        print("CAM warmup:", exc, flush=True)
            elif command == "end":
                self.running = False
            elif COLOR_CALIBRATION.active:
                self.serial.send("CAL ACTIVE", MSG_ERROR)
            elif command == "1":
                value, _ = self.scanner.snapshot()
                if value is None and not self.scanner.running():
                    self.start_task_scan()
                self.task_requested = True
                self.deliver_task_if_ready()
            elif command.startswith("&"):
                from raw_color_first import pending_colours

                colours = pending_colours(command)
                run_height_grasp_target(
                    self.cameras, self.serial.send, colours[0], allowed_colors=colours
                )
            elif command in ("j", "k", "l", "m", "n", "o"):
                self.locate_material(command)
            elif command in ("7", "8", "9", "0"):
                fine = command in ("8", "0")
                from station_refinement import refinement_scope
                with refinement_scope(getattr(self, 'station_refinement', 'edge')):
                    run_station_center(
                        self.cameras,
                        self.serial.send,
                        "fine" if fine else "coarse",
                        archive=command in ("9", "0") or os.getenv("SWUST_STATION_TRACE_ALL") == "1",
                        calibrated_camera=self.held_station['camera'] if self.held_station else None,
                        calibrated_target=self.held_station['target'] if self.held_station else None,
                        metric_tenths=getattr(self, 'station_metric_tenths', False),
                    )
                if (
                    fine
                    and self.cameras.ring_capture is not None
                    and self.cameras.ring_capture is not self.cameras.material_capture
                ):
                    self.cameras.ring_capture.release()
            elif command == "d":
                self.serial.send("000000000", MSG_POSITION)
            elif command in KINDS:
                self.recognize(command)
            else:
                self.serial.send("UNKNOWN COMMAND", MSG_ERROR)
        except (
            RecognitionError,
            OSError,
            ValueError,
            KeyError,
            TypeError,
            cv2.error,
        ) as exc:
            print("Vision error:", command, exc, flush=True)
            self.serial.send(
                str(exc) if isinstance(exc, RecognitionError) else "VISION ERROR",
                MSG_ERROR,
            )
            self.cameras.close_positioning()

    def reboot_jetson(self):
        try:
            self.serial.send("rebooting", MSG_STATUS)
            self.serial.port.flush()
            subprocess.run(["/bin/systemctl", "reboot"], check=True, timeout=10)
        except (OSError, subprocess.SubprocessError) as exc:
            print("Jetson重启失败:", exc, flush=True)
            self.serial.send("REBOOT FAILED", MSG_ERROR)

    def close(self):
        if self.dynamic is not None:
            self.dynamic.close()
        self.scanner.close()
        self.cameras.close()
        self.serial.port.close()

    def run(self):
        try:
            if os.name == "posix":
                preparations = (self.cameras.prepare_task,) if (os.getenv('SWUST_QR_ONLY') == '1' or os.getenv('SWUST_MOTION_STATION_TEST') == '1') else (self.cameras.prepare_task, self.cameras.material)
                for prepare in preparations:
                    try:
                        prepare()
                    except (
                        RecognitionError,
                        OSError,
                        ValueError,
                        TypeError,
                        cv2.error,
                    ) as exc:
                        print(
                            "Camera prewarm failed; will retry on request:",
                            exc,
                            flush=True,
                        )
            self.serial.send("ready", MSG_STATUS)
            while self.running:
                if self.paused:
                    # 暂停后进程保持存活，防止systemd重新占用维护串口。
                    time.sleep(0.1)
                    continue
                command = self.serial.receive()
                if command:
                    self.handle_command(command)
                else:
                    time.sleep(0.01)
                self.deliver_task_if_ready()
                if self.dynamic is not None:
                    self.dynamic.poll()
                if time.monotonic() - self.last_command_time > 300:
                    print("警告: 300秒未收到任何数据，检查连接...", flush=True)
                    self.last_command_time = time.monotonic()
        except KeyboardInterrupt:
            print("程序被用户终止", flush=True)
        finally:
            self.close()


def main():
    import serial

    port = serial.Serial(
        "/dev/ttyUSB0",
        int(os.getenv("SWUST_VISION_BAUD", "9600")),
        bytesize=serial.EIGHTBITS,
        stopbits=serial.STOPBITS_ONE,
        parity=serial.PARITY_NONE,
        timeout=0.1,
    )
    VisionService(port).run()


def vision_restart_sequence(command):
    """维护重启只接受带序号和CRC的完整行；串口噪声中的单个r不能重启服务。"""
    import re
    from binascii import crc_hqx
    if not re.fullmatch(r'~VRST:[0-9A-F]{8}:[0-9A-F]{4}', command):
        return None
    body, checksum = command[1:].rsplit(':', 1)
    if crc_hqx(body.encode('ascii'), 0xffff) != int(checksum, 16):
        return None
    return int(body.split(':')[1], 16)


if __name__ == "__main__":
    main()
