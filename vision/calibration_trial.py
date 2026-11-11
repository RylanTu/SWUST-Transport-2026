from camera_bindings import STATION_CAMERA, CAMERA_FPS
"""专用标定事务：单次试抓与整段试放共用串口锁，不启动比赛路线。"""
import json
import math
import time
import uuid
from pathlib import Path
import cv2
from dynamic_pick_service import DynamicPickService


def baseline(agent, push, lift, confirmed):
    """采用独立实测的当前软件坐标，不进行回零搜索，不输出移动命令。"""
    if confirmed is not True or any(isinstance(v,bool) or not isinstance(v,(float,int)) or not math.isfinite(v) for v in (push,lift)):
        raise ValueError('先独立测量当前前推/升降坐标并确认停稳')
    if not 0<=push<=200 or not 0<=lift<=135 or lift!=int(lift) or abs(push*10-round(push*10))>1e-6:
        raise ValueError('机械基准范围或分辨率错误')
    if not agent.serial_lock.acquire(False): raise ValueError('已有动作执行中')
    try:
        if agent.exchange('Q',0,4)!='DUAL CAM V1' or agent.exchange('t',0,4)!='TRIAL V1':
            raise ValueError('需要新版统一标定固件')
        for op,value in [('h',int(lift)),('E',int(round(push*10))%10),('b',int(push))]:
            if agent.exchange(op,value)!='DONE': raise ValueError('机械基准未完整确认')
        agent.uncertain=False
        result=agent.pose()
        if not result.get('ready'): raise ValueError('基准读回未就绪')
        return result
    except Exception:
        agent.uncertain=True
        raise
    finally:
        agent.serial_lock.release()


def move_pose(agent, target, confirmed):
    if confirmed is not True or not isinstance(target, list) or len(target) != 3:
        raise ValueError("确认本次携料路径并填写推/降/角")
    p, z, a = target
    if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in target):
        raise ValueError("姿态须为有限数字")
    if not 1 <= p <= 200 or not 0 <= z <= 135 or z != int(z) or not 0 <= a <= 360:
        raise ValueError("姿态超出机械范围")
    if any(abs(v*10-round(v*10)) > 1e-6 for v in (p,a)):
        raise ValueError("推杆/回转分辨率为0.1")
    if not agent.serial_lock.acquire(False):
        raise ValueError("已有动作执行中")
    try:
        pose = agent.pose()
        if agent.uncertain or not pose.get('ready'):
            raise ValueError("先确认机械基准，不能从未知姿态执行整段动作")
        def command(op, value):
            if agent.exchange(op, value) != 'DONE':
                raise ValueError("放置动作未确认完成："+op)
        # 不放开夹爪；每步必须确认再发下一步，失败时不自动重发或撤回。
        command('M', 0)
        command('E', 0); command('N', 10)
        command('E', int(round(a*10))%10); command('Z', int(a))
        command('E', int(round(p*10))%10); command('N', int(p))
        command('M', int(z))
        result = agent.pose()
        if not result.get('ready') or abs(result['push_mm']-p)>.2 or abs(result['lift_mm']-z)>1 or abs(result['yaw_deg']-a)>.3:
            raise ValueError("整段动作读回与目标不一致")
        return result
    except Exception:
        agent.uncertain = True
        raise
    finally:
        agent.serial_lock.release()


class TrialCamera:
    """试抓期间独占夹爪原图；尺寸不符直接拒绝，不静默回退。"""
    def __init__(self, device, size):
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        self.cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS["station" if device == STATION_CAMERA else "gripper"])
        # 使用UVC原生枚举，避免OpenCV版本把0.75截断成手动曝光。
        from qr_capture import configure_qr_exposure
        try:
            configure_qr_exposure(device)
        except Exception:
            self.cap.release()
            raise
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.size = tuple(size)
        for _ in range(12):
            ok, frame = self.read()
            if not ok:
                self.cap.release()
                raise ValueError('试抓相机原图模式未就绪')
    def read(self):
        ok, frame = self.cap.read()
        return (ok and frame is not None and frame.shape[1::-1] == self.size), frame
    def material(self):
        return self
    def close(self):
        self.cap.release()


def run_trial(agent, config, color, confirmed):
    if confirmed is not True or isinstance(color, bool) or color not in range(1,7):
        raise ValueError('确认单次试抓并选择颜色1～6')
    if config.get('calibration_trial') is not True:
        raise ValueError('必须使用单次试验配置')
    # 动作前完整检查；正式加载器仍不接受试验配置。
    service = DynamicPickService(None, None, config, calibration_trial=True)
    service.load()
    if not agent.serial_lock.acquire(False):
        raise ValueError('已有动作执行中')
    camera = None
    log = []
    trial_id = uuid.uuid4().hex
    result = dict(trial_id=trial_id, controller_completed=False, outcome='unknown')
    agent.trial_cancel.clear()
    try:
        pose = agent.pose()
        if not pose.get('ready') or agent.uncertain or agent.exchange('t',0,4) != 'TRIAL V1':
            raise ValueError('需要新版标定固件及有效准备位')
        if config.get('pick_strategy') == 'indexed_stop_v5':
            from indexed_stop_pick import IndexedStopPick
            IndexedStopPick(config.get('indexed_search'), service.geometry, service.limits,
                            calibration_trial=True)
            if agent.exchange('j',0,4) != 'INDEXED V5':
                raise ValueError('请编译烧录支持三停位V5的标定源码，旧固件不能试抓')
        current = [pose[k] for k in ('push_mm','lift_mm','yaw_deg')]
        if not service.geometry.corridor(current, current):
            raise ValueError('当前姿态不在已验证工作域')
        with agent.camera_lock:
            from dual_camera_agent import DEVICES
            _, meta = agent.frame('gripper', native=True)
            expected = config['calibration_report']['binding']
            if any(meta[k] != expected[k] for k in ('device','card','size')):
                raise ValueError('试抓相机与标定绑定不一致')
            agent.camera.close(); agent.camera = None; agent.role = None
            camera = TrialCamera(DEVICES['gripper'], config['image_size'])
            service.cameras, service.port = camera, agent.port
            cancelled = False
            def observe(line):
                nonlocal cancelled
                if agent.trial_cancel.is_set():
                    if not cancelled:
                        service.cancel(); cancelled = True
                    return  # 后续遥测不得重新启动同一会话。
                if line:
                    log.append(dict(at=time.monotonic(), message=line))
                    if line.startswith('#X,'):
                        result['controller_completed'] = line.split(',')[-1] == '1'
                    service.handle(line)
                service.poll()
            if agent.trial_cancel.is_set():
                raise ValueError('试抓启动前已取消')
            status = agent.exchange('d',color,28,observer=observe)
            result['outcome'] = 'cancelled' if cancelled else 'awaiting_confirmation' if status=='DONE' and result['controller_completed'] else 'aborted'
            if result['outcome'] != 'awaiting_confirmation':
                agent.uncertain = True
            result['pose'] = agent.pose()
            return result
    except Exception:
        agent.uncertain = True
        raise
    finally:
        try:
            try:
                service.cancel()
            finally:
                if camera:
                    camera.close()
                folder = Path(__file__).with_name('calibration-trials')
                folder.mkdir(exist_ok=True)
                (folder/(trial_id+'.json')).write_text(json.dumps(dict(result=result, telemetry=log),ensure_ascii=False),encoding='utf8')
        finally:
            agent.serial_lock.release()
