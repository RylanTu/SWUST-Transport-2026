"""Jetson本机五帧并行；只取请求后的新帧，不访问电脑。"""
import time
from concurrent.futures import ThreadPoolExecutor
import cv2
import numpy as np
from station_batch_protocol import average_centers
from station_refinement import current_refinement, refinement_scope
from station_remote import prepare, close, StationImageRejected


def analyze(blobs, camera, target, mode):
    from vision_targets import station_view
    from station_ring import find_station_center
    if len(blobs)!=5:raise ValueError('STATION FIVE FRAMES')
    station_view(np.zeros((1080,1920,3),np.uint8),True,target,camera)
    def detect(blob):
        frame=cv2.imdecode(np.frombuffer(blob,np.uint8),cv2.IMREAD_COLOR)
        if frame is None or frame.shape!=(1080,1920,3):raise ValueError('STATION FRAME SIZE')
        view=station_view(frame,True,target,camera)
        with refinement_scope(mode):result=find_station_center(view,target=target)
        if result is None or result.get('kind','center')!='center':return None
        return [float(result['u']),float(result['v'])],result.get('line_angle_deg')
    # 每组任务结束后释放线程；最多五张，不积压过期请求。
    with ThreadPoolExecutor(max_workers=5) as pool:
        features=list(pool.map(detect,blobs))
    try:center=average_centers([r[0] if r else None for r in features])
    except ValueError as exc:raise StationImageRejected(str(exc))
    from held_station_profile import held_line_deviation_deg
    return center,held_line_deviation_deg([r[1] for r in features],camera)


def locate(cameras,camera,target):
    started=time.monotonic()
    try:
        capture=prepare(cameras)
        for attempt in range(3):
            sampling=time.monotonic();blobs=capture.batch();captured=time.monotonic()
            try:center,angle=analyze(blobs,camera,target,current_refinement())
            except StationImageRejected:
                if attempt==2:raise
                continue
            cameras.station_angle_deviation_deg=angle
            print('STATION_LOCAL_BATCH total_ms=%.0f capture_ms=%.0f compute_ms=%.0f center=%.3f,%.3f' %
                  ((time.monotonic()-started)*1000,(captured-sampling)*1000,
                   (time.monotonic()-captured)*1000,*center),flush=True)
            return center
    except StationImageRejected:raise
    except (OSError,ValueError,ImportError,cv2.error) as exc:
        print('STATION_LOCAL_BATCH_FALLBACK '+str(exc),flush=True)
        close(cameras)
        return None
