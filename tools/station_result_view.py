"""电脑留档结果展示：只读本地文件，不调用相机、串口或识别服务。"""
import json
from pathlib import Path
import cv2
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT/'output/station-batch-worker/captures'
PROFILE = ROOT/'output/two-camera-calibration-20261029/held_station_manual_motion.json'


def list_batches():
    return sorted(ARCHIVE.glob('*/result.json'), key=lambda p:p.parent.name, reverse=True)


def load_result(path, index=0, overlay=True):
    """标记画在去畸变原尺寸图上；工作像素不能直接画在1920×1080原图上。"""
    from station_batch_protocol import profile_digest
    from vision_targets import station_view
    result=json.loads(Path(path).read_text(encoding='utf8'))
    config=json.loads(PROFILE.read_text(encoding='utf8'))
    frame=cv2.imread(str(Path(path).parent/('frame-%d.jpg'%index)))
    if frame is None:raise ValueError('图像文件不存在或不可读')
    matched=result.get('calibration_sha256')==profile_digest(config['camera'],config['target'])
    result['profile_matches']=matched
    if matched:
        result['target']=config['target']
        center=result.get('center')
        if center is not None:
            result['correction_mm']=(np.asarray(config['camera']['body_mm_from_working_pixel']) @
                                      (np.asarray(center)-config['target'])).tolist()
    if overlay and matched:
        frame=station_view(frame,True,config['target'],config['camera']).copy()
        def native(point):
            p=(np.asarray(point)+.5)*2.25-.5+[240,0]
            return tuple(np.rint(p).astype(int))
        target=native(config['target'])
        cv2.drawMarker(frame,target,(230,200,60),cv2.MARKER_CROSS,48,3)
        cv2.putText(frame,'TARGET',(target[0]+24,target[1]-24),cv2.FONT_HERSHEY_SIMPLEX,.8,(230,200,60),2)
        centers=result.get('centers',[])
        point=centers[index] if index<len(centers) else None
        if point is not None:
            measured=native(point)
            cv2.circle(frame,measured,17,(85,225,125),3)
            cv2.line(frame,measured,target,(85,225,125),2)
            cv2.putText(frame,'DETECTED',(measured[0]+24,measured[1]+32),cv2.FONT_HERSHEY_SIMPLEX,.8,(85,225,125),2)
        if center is not None:
            cv2.drawMarker(frame,native(center),(80,220,255),cv2.MARKER_DIAMOND,23,2)
    return Image.fromarray(cv2.cvtColor(frame,cv2.COLOR_BGR2RGB)),result
