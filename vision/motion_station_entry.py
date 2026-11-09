"""当前正式运行入口：纯运动、动态扫码与三圆联调，不允许抓放。

正式入口指日常使用入口，不改变标定的人工接受状态，也不自动启用抓取。"""
import argparse
import os
from pathlib import Path


def make_service(port):
    from SWUST2026 import VisionService
    from vision_protocol import MSG_ERROR, MSG_POSITION
    import cv2
    import json, time
    status_path = Path(os.getenv("SWUST_TRIAL_STATUS", "trial-status.json"))

    class MotionStationService(VisionService):
        def publish(self):
            now=time.time()
            if now-getattr(self,'last_publish',0)<1: return
            self.last_publish=now
            value,error=self.scanner.snapshot()
            state=dict(updated=now, acceptance='manual_unvalidated',
                       qr_result=value or self.task, qr_error=error,
                       qr_running=self.scanner.running(),
                       mcu_log=getattr(self,'last_mcu_log',''),
                       command=getattr(self,'last_ui_command','等待发车'),
                       visual_phase=getattr(self,'visual_phase','waiting'),
                       last_reply=getattr(self,'last_ui_reply',''),
                       station_correction_mm=getattr(self,'last_station_mm',None),
                       station_profile_loaded=self.held_station is not None)
            temp=status_path.with_suffix('.tmp')
            temp.write_text(json.dumps(state,ensure_ascii=False),encoding='utf8')
            temp.replace(status_path)

        def deliver_task_if_ready(self):
            super().deliver_task_if_ready()
            self.publish()

        def handle_command(self, command):
            command = command.strip()
            # 主控诊断是单向日志，不得回错误帧覆盖扫码结果或握手。
            if command.startswith('~'):
                self.last_command_time=time.monotonic()
                print('MCU_LOG '+command, flush=True)
                self.last_mcu_log=command
                self.publish()
                return
            self.last_ui_command=command
            if command in ('q','1'):
                self.visual_phase='qr_processing'
            elif command in ('7','9'):
                self.visual_phase='station_processing'
            elif command.startswith('#H,'):
                self.visual_phase='station_ready'
            elif command in ('h','c'):
                self.visual_phase='waiting'
            self.last_publish=0
            self.publish()
            print('TRIAL_COMMAND '+command, flush=True)
            if command=='c':
                self.task_requested=False
                self.scanner.close()
                self.last_publish=0; self.publish()
                return
            if command == 'w':
                # 转臂期间只预热专用三圆相机，不计算或回传坐标。
                # 正式7/9请求的batch仍只取请求之后的新鲜帧。
                from station_remote import enabled, prepare
                try:
                    if enabled():
                        prepare(self.cameras)
                    else:
                        self.cameras.ring((1920, 1080))
                except (OSError, ValueError, RuntimeError, cv2.error) as exc:
                    # 预热失败留日志，由正式定位请求重试；不发错误帧覆盖扫码结果。
                    print('STATION_PREWARM retry on request: %s' % exc, flush=True)
                return
            if command in ('h','q','1','p'):
                return super().handle_command(command)
            # 只接受当前纯运动固件的显式握手，避免其它固件误用试用矩阵。
            if command.startswith("#H,") and command.split(",")[3:4] == ["M"]:
                return super().handle_command(command)
            if command in ("7", "9") and self.held_station is not None:
                return super().handle_command(command)
            self.serial.send("MOTION ONLY", MSG_ERROR)
    service=MotionStationService(port)
    # 启动时预热专用相机，避免到站后才付出打开和曝光收敛的等待。
    from station_remote import enabled, prepare
    if enabled():
        try:
            prepare(service.cameras)
        except (OSError, ValueError, ImportError) as exc:
            print('STATION_PREWARM fallback: %s' % exc, flush=True)
    original_send=service.serial.send
    def send(payload, kind):
        result=original_send(payload,kind)
        service.last_ui_reply=str(payload)
        if kind==MSG_ERROR:service.visual_phase='error'
        elif kind==MSG_POSITION:service.visual_phase='station_result'
        if kind==MSG_POSITION and len(str(payload))>=10 and str(payload)[8:10] in ('2A','2B'):
            packet=str(payload)
            if packet[:8].isdigit():
                if packet[9]=='B':
                    service.last_station_mm=[round((int(packet[:4])-5000)*.1,1),round((int(packet[4:8])-5000)*.1,1)]
                else:
                    service.last_station_mm=[round((int(packet[:4])-316)*1.1805555,2),round((int(packet[4:8])-238)*1.1805555,2)]
        service.last_publish=0;service.publish()
        return result
    service.serial.send=send
    return service


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--check-only", action="store_true")
    args = parser.parse_args()
    import json
    from held_station_profile import load_held_station
    config = json.loads(args.config.read_text(encoding="utf8"))
    load_held_station(config["pickup_yaw_deg"], args.config, allow_manual=True)
    if config.get("acceptance") != "manual_unvalidated":
        raise ValueError("此入口仅用于明确人工接受的纯运动配置")
    print("人工接受、未完成独立验收；启用动态扫码和三圆位置修正", flush=True)
    if args.check_only:
        return
    os.environ["SWUST_HELD_STATION_CONFIG"] = str(args.config.resolve())
    os.environ["SWUST_MOTION_STATION_TEST"] = "1"
    os.environ["SWUST_STATION_TRACE_ALL"] = "1"
    os.environ.setdefault("SWUST_STATION_BATCH_URL", "http://192.168.137.1:18982")
    os.environ["SWUST_QR_ONLY"] = "0"
    os.environ["SWUST_QR_NATIVE_MJPEG"] = "1"
    os.environ["SWUST_QR_EXPOSURE_US"] = "2000"
    import serial
    port = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.1, exclusive=True)
    try:
        make_service(port).run()
    finally:
        port.close()


if __name__ == "__main__":
    main()
