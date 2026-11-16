"""通过当前服务的读帧线程拍照；不抢占相机，不向主控发送命令。"""
import json
import re
import threading
import time
from pathlib import Path
import cv2
from archive_storage import ArchiveSpaceGuard


class ManualPhoto:
    def __init__(self, base='/home/rylantu/vision'):
        self.base=Path(base);self.pending=None;self.worker=None

    def reply(self, token, value):
        folder=self.base/'manual-photos';folder.mkdir(exist_ok=True)
        path=folder/(token+'.json');temporary=path.with_suffix('.tmp')
        temporary.write_text(json.dumps(value,ensure_ascii=False),encoding='utf8');temporary.replace(path)

    def save(self, token, frame, metadata):
        try:
            folder=self.base/'manual-photos'
            ArchiveSpaceGuard(folder).require(frame.nbytes+65536)
            folder.mkdir(exist_ok=True)
            ok,jpeg=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,97])
            if not ok:raise RuntimeError('JPEG编码失败')
            sample=frame[::8,::8]
            if sample.mean()<8 and (sample>32).mean()<.01:
                metadata=dict(metadata,warning='当前画面很暗，请检查现场照明、镜头遮挡和相机连接。')
            path=folder/(token+'.jpg');temporary=path.with_suffix('.pending')
            temporary.write_bytes(jpeg.tobytes());temporary.replace(path)
            self.reply(token,dict(metadata,ok=True,image=path.name))
        except Exception as exc:
            try:self.reply(token,dict(ok=False,error=str(exc)))
            except OSError:pass

    def poll(self, service):
        request=self.base/'manual-photo-request.json'
        if self.pending is None:
            if self.worker is not None and self.worker.is_alive():return
            if not request.is_file():return
            try:
                value=json.loads(request.read_text())
                age=time.time()-request.stat().st_mtime
                request.unlink()
                token=value.get('id','')
                if not re.fullmatch('[a-f0-9]{32}',token):return
                if not 0<=age<=30:
                    self.reply(token,dict(ok=False,error='拍照请求已过期，请重新拍照'));return
                self.pending=(token,time.monotonic())
            except (OSError,ValueError):return
        token,started=self.pending
        try:
            dynamic=getattr(service,'dynamic',None)
            reader=getattr(dynamic,'reader',None)
            source='gripper_tracking'
            if reader is None:
                if getattr(service,'visual_phase','waiting') not in ('waiting','raw_pick_end') or service.scanner.running():
                    raise RuntimeError('当前正在扫码或定位，请结束后拍照')
                source='gripper_idle'
                reader=service.cameras.material_warm_reader
                if reader is None:
                    service.cameras.prepare_material()
                    return
            stamp,frame=reader.snapshot() or (None,None)
            if frame is None or not 0<=time.monotonic()-stamp<=.5:
                if time.monotonic()-started<8:return
                raise RuntimeError('未取得新鲜图像，请检查相机')
            pose=getattr(dynamic,'indexed_pose',None) if source=='gripper_tracking' else None
            metadata=dict(source=source,capture_monotonic=stamp,saved_unix=time.time(),
                pose=pose.tolist() if pose is not None else None,pose_source='latest_feedback_not_exposure_matched',
                requested_exposure_us=service.cameras.material_exposure_us,shape=list(frame.shape))
            self.pending=None
            self.worker=threading.Thread(target=self.save,args=(token,frame,metadata),daemon=True)
            self.worker.start()
        except Exception as exc:
            self.pending=None
            self.reply(token,dict(ok=False,error=str(exc)))
