"""持料三圆电脑端：原生JPEG、五帧并行、独立有界队列，不持有运动串口。"""
import argparse
import json
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import cv2
import numpy as np
from station_batch_protocol import unpack_frames, profile_digest, average_centers
from held_station_profile import load_held_station
from vision_targets import station_view
from station_ring import find_station_center

VERSION = 'held-station-batch-v1'


def serve(host, port, token, profile, archive, run=True):
    config = load_held_station(155.2, profile, allow_manual=True)
    digest = profile_digest(config['camera'], config['target'])
    archive = Path(archive)
    archive.mkdir(parents=True, exist_ok=True)
    # 独立进程设置，避免影响扫码worker的线程配置。
    cv2.setNumThreads(1)
    station_view(np.zeros((1080, 1920, 3), np.uint8), True,
                 config['target'], config['camera'])
    pool = ThreadPoolExecutor(max_workers=5)
    capacity = threading.BoundedSemaphore(1)

    def detect(blob):
        frame = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
        if frame is None or frame.shape != (1080, 1920, 3):
            raise ValueError('STATION FRAME SIZE')
        view = station_view(frame, True, config['target'], config['camera'])
        result = find_station_center(view, target=config['target'])
        if result is None or result.get('kind', 'center') != 'center':
            return None
        return [float(result['u']), float(result['v'])]

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, value):
            data = json.dumps(value, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def authorized(self):
            return self.headers.get('Authorization') == 'Bearer ' + token

        def do_GET(self):
            if self.path != '/health' or not self.authorized():
                self.send_error(403)
                return
            self.reply(200, dict(version=VERSION, calibration_sha256=digest,
                                 serial_owner=False, workers=5))

        def do_POST(self):
            self.connection.settimeout(2)
            if self.path != '/station-batch' or not self.authorized():
                self.send_error(403)
                return
            if not capacity.acquire(False):
                self.send_error(503)
                return
            request_id = self.headers.get('X-Request-ID', '')
            try:
                uuid.UUID(request_id)
                if self.headers.get('X-Calibration') != digest:
                    raise ValueError('STATION CALIBRATION MISMATCH')
                size = int(self.headers['Content-Length'])
                if not 0 < size <= 10 * 1024 * 1024:
                    raise ValueError('STATION BATCH SIZE')
                started = time.perf_counter()
                body = self.rfile.read(size)
                if len(body) != size:
                    raise ValueError('STATION TRUNCATED BODY')
                blobs = unpack_frames(body)
                received = time.perf_counter()
                # 保留相机原始压缩图，不二次压缩；每次请求独立目录和元数据。
                folder = archive / (str(time.time_ns()) + '-' + request_id)
                folder.mkdir()
                for index, blob in enumerate(blobs):
                    (folder / ('frame-%d.jpg' % index)).write_bytes(blob)
                centers = list(pool.map(detect, blobs))
                result = dict(request_id=request_id, calibration_sha256=digest,
                              centers=centers, received_at=time.time(),
                              upload_ms=(received-started)*1000,
                              compute_save_ms=(time.perf_counter()-received)*1000)
                try:
                    result['center'] = average_centers(centers)
                    result['ok'] = True
                except ValueError as exc:
                    result.update(ok=False, error=str(exc))
                (folder / 'result.json').write_text(json.dumps(result, indent=2), encoding='utf8')
                # 有界留档，最多400批；仅清理本服务创建的帧与结果文件。
                folders = sorted(p for p in archive.iterdir() if p.is_dir() and (p/'result.json').exists())
                for old in folders[:-400]:
                    for name in ['result.json'] + ['frame-%d.jpg' % i for i in range(5)]:
                        (old/name).unlink(missing_ok=True)
                    try:
                        old.rmdir()
                    except OSError:
                        pass
                self.reply(200, result)
            except (ValueError, KeyError, TypeError, cv2.error) as exc:
                self.reply(400, dict(error=str(exc), request_id=request_id))
            except (OSError, TimeoutError):
                pass
            finally:
                capacity.release()

    server = ThreadingHTTPServer((host, port), Handler)
    server.batch_pool = pool
    if run:
        try:
            server.serve_forever()
        finally:
            server.server_close()
            pool.shutdown()
    return server


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.137.1')
    parser.add_argument('--port', type=int, default=18982)
    parser.add_argument('--token-file', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--archive', type=Path, required=True)
    args = parser.parse_args()
    serve(args.host, args.port, args.token_file.read_text().strip(), args.profile, args.archive)
