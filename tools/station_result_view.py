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


def working_to_raw(point, camera):
    """640×480去畸变工作坐标→1920×1080原始采集坐标，与station_undistort互逆。"""
    matrix=np.asarray(camera['camera_matrix'], dtype=np.float64)
    distortion=np.asarray(camera['distortion'], dtype=np.float64)
    ray=np.linalg.solve(matrix, np.array([point[0], point[1], 1.0]))
    transform=np.array([[2.25,0,240+.625],[0,2.25,.625],[0,0,1.]])
    pixel,_=cv2.projectPoints(ray.reshape(1,3),np.zeros(3),np.zeros(3),
                             transform @ matrix,distortion)
    return pixel.reshape(2)


def load_result(path, index=0, overlay=True):
    """保留原始采集图，识别标记经畸变反投影后叠加，不重采样图像。"""
    from station_batch_protocol import profile_digest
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
        if frame.shape[:2] != (1080,1920):
            raise ValueError('原图标记仅支持当前1920×1080三圆相机')
        def native(point):
            p=working_to_raw(point,config['camera'])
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
