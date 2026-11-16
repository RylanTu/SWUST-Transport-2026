"""持料三圆远程计算入口：校验请求归属，失败不产生坐标，由调用方重试电脑。"""
import json
import math
import os
import time
import uuid
from urllib.request import Request
from keepalive_http import urlopen
import numpy as np
from station_refinement import current_refinement
from station_batch_protocol import pack_frames, profile_digest, average_centers


class StationImageRejected(ValueError):
    """有效回包中的图像拒绝；不代表连接或相机故障。"""


def enabled():
    return os.getenv('SWUST_STATION_BATCH_URL', '') != ''


def prepare(cameras):
    if getattr(cameras, 'station_native', None) is None:
        from camera_bindings import STATION_CAMERA
        from station_native_capture import StationMJPEG
        # fallback曾使用普通管线时，先释放同一设备，不能两个管线争用相机。
        if cameras.ring_capture is not None:
            cameras.ring_capture.release()
            cameras.ring_capture = None
        cameras.station_native = StationMJPEG(STATION_CAMERA)
    return cameras.station_native


def close(cameras):
    capture = getattr(cameras, 'station_native', None)
    if capture is not None:
        capture.release()
        cameras.station_native = None


def validate_reply(reply, request_id, digest):
    if reply.get('request_id') != request_id or reply.get('calibration_sha256') != digest:
        raise ValueError('STATION REPLY MISMATCH')
    if reply.get('ok') is not True:
        reason = reply.get('error', 'STATION REMOTE NO CENTER')
        if reason in ('STATION UNSTABLE', 'STATION FIVE VALID FRAMES'):
            raise StationImageRejected(reason)
        raise ValueError(reason)
    center = average_centers(reply['centers'])
    received = np.asarray(reply['center'], dtype=float)
    if received.shape != (2,) or not np.isfinite(received).all() or not np.allclose(center, received, atol=1e-6, rtol=0):
        raise ValueError('STATION MEAN MISMATCH')
    return center


def locate(cameras, camera, target):
    started = time.monotonic()
    try:
        capture = prepare(cameras)
        # 最多三组新鲜五帧；不混合不同请求，不放宽4像素稳定门槛。
        # 每组失败保留已预热管线；仅通信/设备故障进入原本地回退。
        for attempt in range(3):
            sampling = time.monotonic()
            blobs = capture.batch()
            captured = time.monotonic()
            digest = profile_digest(camera, target)
            request_id = str(uuid.uuid4())
            request = Request(os.environ['SWUST_STATION_BATCH_URL'].rstrip('/')+'/station-batch',
                              data=pack_frames(blobs), headers={
                                  'Authorization': 'Bearer '+os.environ['SWUST_WORKER_TOKEN'],
                                  'X-Request-ID': request_id, 'X-Calibration': digest,
                                  'X-Receipt-Required':'1',
                                  'X-Station-Refinement': current_refinement(),
                                  'Content-Type': 'application/octet-stream'})
            with urlopen(request, timeout=1.5) as response:
                if response.accepted_id!=request_id:
                    raise ValueError('STATION RECEIPT MISMATCH')
                print('STATION_PC_ACCEPTED id=%s elapsed_ms=%.0f' %
                      (request_id,(time.monotonic()-captured)*1000),flush=True)
                payload = response.read(65537)
            if len(payload) > 65536 or time.monotonic()-captured > 1.5:
                raise TimeoutError('STATION REMOTE STALE')
            try:
                reply = json.loads(payload)
                if reply.get('refinement', 'edge') != current_refinement():
                    raise ValueError('STATION REFINEMENT MISMATCH')
                center = validate_reply(reply, request_id, digest)
            except StationImageRejected as exc:
                print('STATION_IMAGE_RETRY attempt=%d reason=%s elapsed_ms=%.0f' %
                      (attempt+1, exc, (time.monotonic()-started)*1000), flush=True)
                if attempt == 2:
                    raise
                continue
            print('STATION_REMOTE id=%s total_ms=%.0f capture_ms=%.0f transfer_compute_ms=%.0f center=%.3f,%.3f' %
                  (request_id, (time.monotonic()-started)*1000, (captured-sampling)*1000,
                   (time.monotonic()-captured)*1000, *center), flush=True)
            angle = reply.get('angle_deviation_deg')
            if type(angle) in (int, float) and math.isfinite(angle) and -90 <= angle <= 90:
                cameras.station_angle_deviation_deg = angle
                print('STATION_ANGLE source=pc deviation_deg=%+.2f' % angle, flush=True)
            return center
    except StationImageRejected:
        raise
    except (OSError, ValueError, KeyError, TypeError, ImportError) as exc:
        print('STATION_REMOTE_FAILED %s: %s' % (type(exc).__name__, exc), flush=True)
        close(cameras)
        return None
