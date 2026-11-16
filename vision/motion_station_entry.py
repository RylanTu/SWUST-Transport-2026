"""统一联调入口：扫码、三圆；显式试抓环境下接受V5抓取请求。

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
            if os.getenv('SWUST_RAW_PICK_TRIAL')=='1':
                from manual_photo import ManualPhoto
                if not hasattr(self,'manual_photo'):self.manual_photo=ManualPhoto()
                try:self.manual_photo.poll(self)
                except OSError as exc:print('MANUAL_PHOTO_ERROR '+str(exc),flush=True)
            value,error=self.scanner.snapshot()
            qr_source = getattr(self.scanner, 'result_source', None)
            state=dict(updated=now, acceptance='manual_unvalidated',
                       qr_result=value or self.task, qr_error=error,
                       qr_running=self.scanner.running(),
                       qr_compute_source=qr_source(value) if qr_source else None,
                       station_compute_source=getattr(self.cameras, 'station_compute_source', None),
                       mcu_log=getattr(self,'last_mcu_log',''),
                       command=getattr(self,'last_ui_command','等待发车'),
                       visual_phase=getattr(self,'visual_phase','waiting'),
                       last_reply=getattr(self,'last_ui_reply',''),
                       station_correction_mm=getattr(self,'last_station_mm',None),
                       station_angle_deviation_deg=getattr(self.cameras,'station_angle_deviation_deg',None),
                       station_profile_loaded=self.held_station is not None)
            if getattr(self,'dynamic',None) is not None:
                indexed=getattr(self.dynamic,'indexed',None)
                pose=getattr(self.dynamic,'indexed_pose',None)
                state['grasp']=dict(phase=getattr(indexed,'phase','waiting'),
                    color=getattr(self.dynamic,'color',None),session=self.dynamic.session,
                    compute_source=getattr(self.dynamic, 'compute_source', None),
                    pose=pose.tolist() if pose is not None else None)
            archive=getattr(getattr(self,'dynamic',None),'frame_archive',None)
            state['archive_warning']=getattr(getattr(archive,'space',None),'reason',None)
            state['archive_root']=os.getenv('SWUST_RAW_PICK_ARCHIVE')
            state['archive_stats']=dict(saved=getattr(archive,'saved',0),skipped=getattr(archive,'dropped',0),
                                       last_write_ms=getattr(archive,'write_ms',0))
            temp=status_path.with_suffix('.tmp')
            try:
                temp.write_text(json.dumps(state,ensure_ascii=False),encoding='utf8')
                temp.replace(status_path)
            except OSError as exc:
                # 状态展示失败不能中断串口控制；磁盘满时避免每帧刷日志。
                tick=time.monotonic()
                if tick-getattr(self,'last_status_error',float('-inf'))>=30:
                    self.last_status_error=tick
                    print('STATUS_WRITE_ERROR '+str(exc),flush=True)

        def deliver_task_if_ready(self):
            super().deliver_task_if_ready()
            self.publish()

        def handle_command(self, command):
            command = command.strip()
            if command in ('p', 'w'):
                # 活跃会话内的重复/迟到预热不可取消抓取或打开第二路采集。
                dynamic = getattr(self, 'dynamic', None)
                if dynamic is not None and dynamic.session is not None:
                    print('CAMERA_PREWARM skipped: raw session active', flush=True)
                    return
                try:
                    if command == 'p':
                        self.cameras.prepare_material()
                    else:
                        self.cameras.close_material()
                        from station_remote import enabled, prepare
                        if enabled() or os.getenv('SWUST_STATION_LOCAL_BATCH')=='1':
                            prepare(self.cameras)
                        else:
                            self.cameras.ring((1920, 1080))
                    print('CAMERA_PREWARM ready: '+command, flush=True)
                except (OSError, ValueError, RuntimeError, cv2.error) as exc:
                    print('CAMERA_PREWARM retry on request: %s' % exc, flush=True)
                return
            if command in ('7', '9'):
                # 即使漏发w，也先终止抓取读帧，再将采集资源交给三圆。
                if getattr(self, 'dynamic', None) is not None:
                    self.dynamic.cancel()
                self.cameras.close_material()
            if os.getenv('SWUST_RAW_PICK_TRIAL')=='1' and command.startswith(('#D,','#A,','#X,','#T,')):
                # 原纯运动入口仍禁止抓取；显式试抓交给共用V5限位和验收处理。
                self.last_ui_command=command
                self.visual_phase='raw_pick'
                super().handle_command(command)
                if command.startswith('#X,'):
                    self.visual_phase='raw_pick_end'
                    self.last_publish=0
                self.publish()  # 沿用1秒节流，不按20ms遥测频率写文件。
                return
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
                self.cameras.station_compute_source = None
                self.cameras.station_angle_deviation_deg = None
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
            if command in ('h','q','1','p'):
                return super().handle_command(command)
            # 只接受当前纯运动固件的显式握手，避免其它固件误用试用矩阵。
            if command.startswith("#H,") and command.split(",")[3:4] == ["M"]:
                return super().handle_command(command)
            if command in ("7", "9") and self.held_station is not None:
                return super().handle_command(command)
            self.serial.send("MOTION ONLY", MSG_ERROR)
    service=MotionStationService(port)
    # 定位相机按固件p/w提前切换，不在启动时常驻三圆采集。
    # 扫码仍由run()独立预热，正式定位仍只取请求后的新鲜帧。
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
    os.environ.setdefault("SWUST_STATION_BATCH_URL", "")
    os.environ["SWUST_QR_ONLY"] = "0"
    os.environ["SWUST_QR_NATIVE_MJPEG"] = "1"
    os.environ["SWUST_QR_EXPOSURE_US"] = "2000"
    import serial
    import cv2
    cv2.setNumThreads(1)  # 五帧外层并行，避免5×4线程争抢四核。
    port = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.1, exclusive=True)
    try:
        make_service(port).run()
    finally:
        port.close()


if __name__ == "__main__":
    main()
