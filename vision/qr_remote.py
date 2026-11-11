"""动态扫码远程解码；网络失败回退本机，不把失败误当作没有二维码。"""
import http.client
import json
import os
import time
import threading
import cv2
from recognition import read_moving_task_qr, task_valid

# 电脑断线时两条连接均可回退，但Jetson本机解码串行，避免CPU争用。
_local_decode_lock = threading.Lock()


class RemoteQR:
    def __init__(self, port=18979, token='', timeout=0.3, host='127.0.0.1'):
        self.port, self.token, self.timeout = port, token, timeout
        self.host = host
        self.connection = None
        self.retry_at = 0.0

    def close(self):
        if self.connection:
            self.connection.close()
        self.connection = None

    def decode(self, frame):
        # 每次只允许一个在途请求；HTTP连接超时后丢弃，禁止迟包串入下一帧。
        if time.monotonic() >= self.retry_at:
            begin = time.monotonic()
            try:
                if isinstance(frame, bytes):
                    jpg = frame
                else:
                    ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
                    if not ok:
                        raise ValueError('JPEG encode failed')
                    jpg = encoded.tobytes()
                if self.connection is None:
                    self.connection = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout)
                self.connection.request('POST', '/qr', jpg, {
                    'Authorization': 'Bearer ' + self.token,
                    'Content-Type': 'image/jpeg'})
                response = self.connection.getresponse()
                data = response.read(4097)
                if response.status != 200 or len(data) > 4096:
                    raise ValueError('Invalid worker response')
                result = json.loads(data)
                if not isinstance(result, dict) or 'value' not in result:
                    raise ValueError('Invalid worker schema')
                value = result['value']
                if value is not None and (not isinstance(value, str) or not task_valid(value)):
                    raise ValueError('Invalid task')
                if value:
                    print('QR_REMOTE ms=%.1f value=%s' % ((time.monotonic()-begin)*1000, value), flush=True)
                return None if value is None else dict(kind='qr', value=value, confidence=None, compute_source='pc')
            except (OSError, http.client.HTTPException, ValueError, TypeError, cv2.error) as exc:
                self.close()
                self.retry_at = time.monotonic() + 2.0
                print('QR_LOCAL_FALLBACK', type(exc).__name__, flush=True)
        with _local_decode_lock:
            if isinstance(frame, bytes):
                from qr_mjpeg import decode_jpeg
                frame = decode_jpeg(frame)
            found = read_moving_task_qr(frame)
            return dict(found, compute_source='jetson') if found is not None else None
