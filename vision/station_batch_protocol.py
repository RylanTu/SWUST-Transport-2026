"""三圆原生JPEG批处理协议。只返回像素圆心，毫米换算仍由Jetson现有标定完成。"""
import hashlib
import json
import struct
import numpy as np


def profile_digest(camera, target):
    payload = json.dumps(dict(camera=camera, target=list(target)), sort_keys=True,
                         separators=(',', ':'), allow_nan=False).encode()
    return hashlib.sha256(payload).hexdigest()


def pack_frames(blobs):
    if len(blobs) != 5:
        raise ValueError('STATION FIVE FRAMES')
    return b''.join(struct.pack('!I', len(blob)) + blob for blob in blobs)


def unpack_frames(body):
    blobs, offset = [], 0
    for _ in range(5):
        if offset + 4 > len(body):
            raise ValueError('STATION TRUNCATED HEADER')
        length = struct.unpack_from('!I', body, offset)[0]
        offset += 4
        if not 0 < length <= 2 * 1024 * 1024 or offset + length > len(body):
            raise ValueError('STATION FRAME LENGTH')
        blobs.append(body[offset:offset + length])
        offset += length
    if offset != len(body):
        raise ValueError('STATION TRAILING DATA')
    return blobs


def average_centers(centers):
    """五张均须有效，整组任意两帧不超过4工作像素，避免缓慢漂移漏检。"""
    if len(centers) != 5 or any(point is None for point in centers):
        raise ValueError('STATION FIVE VALID FRAMES')
    points = np.asarray(centers, dtype=float)
    if points.shape != (5, 2) or not np.isfinite(points).all():
        raise ValueError('STATION INVALID CENTER')
    if (points < 0).any() or (points[:, 0] > 640).any() or (points[:, 1] > 480).any():
        raise ValueError('STATION CENTER RANGE')
    if (np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2) > 4).any():
        raise ValueError('STATION UNSTABLE')
    return points.mean(axis=0).tolist()
