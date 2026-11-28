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
    content = dict(
        geometry=config,
        color=COLOR_CALIBRATION.saved['groups']['material'],
        algorithm='dynamic-v20-low-light-color',
    )
    return hashlib.sha256(
        json.dumps(content, sort_keys=True, separators=(',', ':')).encode()
    ).hexdigest()


class InferenceBackend:
    def __init__(self, config, local):
        self.config, self.local = config, local
        self.last_source = None
        self.retry_at = 0
        self.digest = calibration_digest(config)

    def detect_all(self, frame, geometry, pose):
        return self.detect(frame, geometry, pose, None, None)

    def _detect_local(self, frame, geometry, pose, material, previous, stop_window):
        """总览识别所有颜色。跟踪时只处理指定颜色，并沿用调用方给定的搜索范围。"""
        if material is None:
            from dynamic_pick_service import detect_all

            return detect_all(frame, geometry, pose, self.config['materials'])
        if stop_window is not None:
            return self.local(
                frame, geometry, pose, material, previous, stop_window=stop_window
            )
        return self.local(frame, geometry, pose, material, previous)

    def detect(self, frame, geometry, pose, material, previous, *, stop_window=None):
        self.last_source = None
        endpoint = self.config.get('worker_url')
        if not endpoint or time.monotonic() < self.retry_at:
            result = self._detect_local(
                frame, geometry, pose, material, previous, stop_window
            )
            self.last_source = 'jetson'
            return result
        import os

        token = os.environ.get('SWUST_WORKER_TOKEN')
        if not token:
            raise ValueError('DYNAMIC WORKER TOKEN')
        jpeg = self.config.get('worker_image_codec') == 'jpeg'
        extension, encoding = (
            ('.jpg', [cv2.IMWRITE_JPEG_QUALITY, 95])
            if jpeg
            else ('.png', [cv2.IMWRITE_PNG_COMPRESSION, 1])
        )
        ok, encoded = cv2.imencode(extension, frame, encoding)
        if not ok:
            raise ValueError('DYNAMIC ENCODE')
        request_id = uuid.uuid4().hex
        headers = {
            'Authorization': 'Bearer ' + token,
            'X-Request-ID': request_id,
            'X-Calibration': self.digest,
            'X-Pose': json.dumps(list(map(float, pose))),
            'X-Color': '*' if material is None else str(material['color']),
            'X-Previous': json.dumps(
                None if previous is None else list(map(float, previous))
            ),
            'Content-Type': 'image/jpeg' if jpeg else 'image/png',
        }
        if stop_window is not None:
            center, radius = stop_window
            headers['X-Stop-Window'] = json.dumps([*map(float, center), float(radius)])
        request = Request(
            endpoint.rstrip('/') + '/dynamic', data=encoded.tobytes(), headers=headers
        )
        started = time.monotonic()
        try:
            with urlopen(request, timeout=0.5) as response:
                if response.headers.get('X-Request-ID') != request_id:
                    raise ValueError('DYNAMIC REQUEST MISMATCH')
                raw = response.read(8193)
                if len(raw) > 8192:
                    raise ValueError('DYNAMIC RESPONSE LENGTH')
                body = json.loads(raw)
            if time.monotonic() - started > 0.5:
                raise TimeoutError('DYNAMIC PC TOTAL TIMEOUT')
            if body.get('calibration_sha256') != self.digest:
                raise ValueError('DYNAMIC CALIBRATION MISMATCH')
            if material is None:
                groups = body['colors']
                if set(groups) != set(self.config['materials']):
                    raise ValueError('DYNAMIC COLORS INVALID')
                result = {
                    c: [np.asarray(p, float) for p in rows]
                    for c, rows in groups.items()
                }
                if any(
                    p.shape != (2,) or not np.isfinite(p).all()
                    for rows in result.values()
                    for p in rows
                ):
                    raise ValueError('DYNAMIC POINT INVALID')
                self.last_source = 'pc'
                return result
            points = [np.asarray(p, float) for p in body['points']]
            if any(p.shape != (2,) or not np.isfinite(p).all() for p in points):
                raise ValueError('DYNAMIC POINT INVALID')
            self.last_source = 'pc'
            return points
        except HTTPError as exc:
            if exc.code not in (408, 429, 502, 503, 504):
                raise ValueError('DYNAMIC WORKER CONFIG %s' % exc.code)
            # HTTP错误说明连接仍可响应；不因80ms级忙碌/服务错误切本机。
            # 本帧作废，下张仍请求电脑。连接异常或真正超时才进入下方回退。
            print(
                'DYNAMIC worker HTTP %s; retry PC on next frame' % exc.code, flush=True
            )
            return {} if material is None else []
        except (URLError, TimeoutError, ConnectionError, OSError):
            pass
        self.retry_at = time.monotonic() + 5
        print('DYNAMIC backend: Jetson on next fresh frame', flush=True)
        return {} if material is None else []
