"""持料三圆电脑端：原生JPEG、五帧并行、独立有界队列，不持有运动串口。"""
import argparse
import json
import threading
import time
import uuid
import socket
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from release_identity import source_digest
LOADED_SOURCE_SHA256 = source_digest()
import cv2
import numpy as np
from station_batch_protocol import unpack_frames, profile_digest, average_centers
from held_station_profile import held_line_deviation_deg, load_held_station
from vision_targets import station_view
from station_ring import find_station_center

VERSION = 'held-station-batch-v1'


def serve(host, port, token, profile, archive, run=True):
    config = load_held_station(155.2, profile, allow_manual=True)
    digest = profile_digest(config['camera'], config['target'])
    archive = Path(archive)
    # 独立进程设置，避免影响扫码worker的线程配置。
    cv2.setNumThreads(1)
    station_view(np.zeros((1080, 1920, 3), np.uint8), True,
                 config['target'], config['camera'])
    pool = ThreadPoolExecutor(max_workers=5)
    capacity = threading.BoundedSemaphore(1)
    from station_archive import StationArchive
    writer = StationArchive(archive)

    from station_refinement import refinement_scope, validate_refinement

    def detect(blob, refinement):
        frame = cv2.imdecode(np.frombuffer(blob, np.uint8), cv2.IMREAD_COLOR)
        if frame is None or frame.shape != (1080, 1920, 3):
            raise ValueError('STATION FRAME SIZE')
        view = station_view(frame, True, config['target'], config['camera'])
        with refinement_scope(refinement):
            result = find_station_center(view, target=config['target'])
        if result is None or result.get('kind', 'center') != 'center':
            return None
        return [float(result['u']), float(result['v'])], result.get('line_angle_deg')

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        def setup(self):
            super().setup()
            self.connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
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
            self.reply(200, dict(version=VERSION, source_sha256=LOADED_SOURCE_SHA256, calibration_sha256=digest,
                                 serial_owner=False, workers=5, archive_warning=writer.space.reason))

        def do_POST(self):
            self.connection.settimeout(2)
            if self.path != '/station-batch' or not self.authorized():
                self.send_error(403)
                return
            if not capacity.acquire(False):
                self.send_error(503)
                return
            request_id = self.headers.get('X-Request-ID', '')
            acknowledged=False
            def finish(value):
                data=json.dumps(value,allow_nan=False).encode()
                self.wfile.write(('%X\r\n'%len(data)).encode()+data+b'\r\n0\r\n\r\n')
                self.wfile.flush()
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
                refinement = validate_refinement(self.headers.get('X-Station-Refinement', 'edge'))
                if self.headers.get('X-Receipt-Required')=='1':
                    self.send_response(200)
                    self.send_header('Transfer-Encoding','chunked')
                    self.send_header('X-Request-Accepted',request_id)
                    self.end_headers();self.wfile.flush()
                    acknowledged=True
                features = list(pool.map(lambda blob: detect(blob, refinement), blobs))
                centers = [feature[0] if feature is not None else None for feature in features]
                result = dict(request_id=request_id, calibration_sha256=digest,
                              centers=centers, refinement=refinement, received_at=time.time(),
                              upload_ms=(received-started)*1000,
                              compute_ms=(time.perf_counter()-received)*1000)
                try:
                    result['center'] = average_centers(centers)
                    result['angle_deviation_deg'] = held_line_deviation_deg(
                        [feature[1] for feature in features], config['camera'])
                    result['ok'] = True
                except ValueError as exc:
                    result.update(ok=False, error=str(exc))
                # 回复优先；磁盘写入、目录轮换不占用请求响应路径。
                if acknowledged:finish(result)
                else:self.reply(200, result)
                writer.submit(str(time.time_ns())+'-'+request_id, blobs, result)
            except (ValueError, KeyError, TypeError, cv2.error) as exc:
                if acknowledged:finish(dict(ok=False,error=str(exc),request_id=request_id,calibration_sha256=digest))
                else:self.reply(400, dict(error=str(exc), request_id=request_id))
            except (OSError, TimeoutError):
                pass
            finally:
                capacity.release()

    server = ThreadingHTTPServer((host, port), Handler)
    server.batch_pool = pool
    server.archive_writer = writer
    if run:
        try:
            server.serve_forever()
        finally:
            server.server_close()
            pool.shutdown()
            writer.close()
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
