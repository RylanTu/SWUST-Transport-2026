"""动态目标电脑识别/Jetson回退；两端使用同一配置和检测函数。
网络超时后的旧帧直接丢弃，下次新帧才回退，不能用超时结果继续下降。
"""
import hashlib
import json
import time
import uuid
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen
import cv2
import numpy as np


def calibration_digest(config):
    from recognition import COLOR_CALIBRATION
    if COLOR_CALIBRATION.load_error or COLOR_CALIBRATION.active:
        raise ValueError('DYNAMIC COLOR CALIBRATION')
    content = dict(geometry=config, color=COLOR_CALIBRATION.saved['groups']['material'], algorithm='dynamic-v10-overview')
    return hashlib.sha256(json.dumps(content, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


class InferenceBackend:
    def __init__(self, config, local):
        self.config, self.local = config, local
        self.retry_at = 0
        self.digest = calibration_digest(config)

    def detect_all(self, frame, geometry, pose):
        return self.detect(frame,geometry,pose,None,None)

    def detect(self, frame, geometry, pose, material, previous):
        endpoint = self.config.get('worker_url')
        if not endpoint or time.monotonic() < self.retry_at:
            if material is None:
                from dynamic_pick_service import detect_all
                return detect_all(frame,geometry,pose,self.config['materials'])
            return self.local(frame, geometry, pose, material, previous)
        import os
        token = os.environ.get('SWUST_WORKER_TOKEN')
        if not token:
            raise ValueError('DYNAMIC WORKER TOKEN')
        ok, encoded = cv2.imencode('.png', frame, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise ValueError('DYNAMIC ENCODE')
        request_id = uuid.uuid4().hex
        request = Request(endpoint.rstrip('/')+'/dynamic', data=encoded.tobytes(), headers={
            'Authorization': 'Bearer '+token, 'X-Request-ID': request_id,
            'X-Calibration': self.digest, 'X-Pose': json.dumps(list(map(float, pose))),
            'X-Color': '*' if material is None else str(material['color']),
            'X-Previous': json.dumps(None if previous is None else list(map(float, previous))),
            'Content-Type': 'image/png'})
        try:
            with urlopen(request, timeout=.08) as response:
                if response.headers.get('X-Request-ID') != request_id:
                    raise ValueError('DYNAMIC REQUEST MISMATCH')
                raw = response.read(8193)
                if len(raw) > 8192:
                    raise ValueError('DYNAMIC RESPONSE LENGTH')
                body = json.loads(raw)
            if body.get('calibration_sha256') != self.digest:
                raise ValueError('DYNAMIC CALIBRATION MISMATCH')
            if material is None:
                groups=body['colors']
                if set(groups)!=set(self.config['materials']):
                    raise ValueError('DYNAMIC COLORS INVALID')
                result={c:[np.asarray(p,float) for p in rows] for c,rows in groups.items()}
                if any(p.shape!=(2,) or not np.isfinite(p).all() for rows in result.values() for p in rows):
                    raise ValueError('DYNAMIC POINT INVALID')
                return result
            points = [np.asarray(p, float) for p in body['points']]
            if any(p.shape != (2,) or not np.isfinite(p).all() for p in points):
                raise ValueError('DYNAMIC POINT INVALID')
            return points
        except HTTPError as exc:
            if exc.code not in (408, 429, 502, 503, 504):
                raise ValueError('DYNAMIC WORKER CONFIG %s' % exc.code)
        except (URLError, TimeoutError, ConnectionError, OSError):
            pass
        self.retry_at = time.monotonic()+5
        print('DYNAMIC backend: Jetson on next fresh frame', flush=True)
        return {} if material is None else []
