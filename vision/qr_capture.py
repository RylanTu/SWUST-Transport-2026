"""USB扫码曝光设置，导入模块不开摄像头或设备。"""

import os
import errno
import struct

EXPOSURE_AUTO = 0x009A0901
EXPOSURE_ABSOLUTE = 0x009A0902
EXPOSURE_AUTO_PRIORITY = 0x009A0903
GET_CONTROL = 0xC008561B
SET_CONTROL = 0xC008561C


def configure_qr_exposure(camera):
    """设置并验证USB扫码相机自动曝光，不启动或停止视频；关闭弱光自动降帧，CSI物块摄像头不受影响。"""
    import fcntl

    device = "/dev/video%d" % camera if isinstance(camera, int) else str(camera)
    if not (device.startswith("/dev/video") or device.startswith("/dev/v4l/by-path/")):
        raise ValueError("QR USB REQUIRED")
    fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    try:
        for control, value in ((EXPOSURE_AUTO, 3), (EXPOSURE_AUTO_PRIORITY, 0)):
            try:
                fcntl.ioctl(fd, SET_CONTROL, struct.pack("Ii", control, value))
            except OSError as exc:
                # 部分960p相机不提供自动降帧开关；自动曝光本身仍必须成功。
                if control != EXPOSURE_AUTO_PRIORITY or exc.errno != errno.EINVAL:
                    raise
        values = []
        for control in (EXPOSURE_AUTO, EXPOSURE_AUTO_PRIORITY):
            data = bytearray(struct.pack("Ii", control, 0))
            try:
                fcntl.ioctl(fd, GET_CONTROL, data, True)
                values.append(struct.unpack("Ii", data)[1])
            except OSError as exc:
                if control != EXPOSURE_AUTO_PRIORITY or exc.errno != errno.EINVAL:
                    raise
                values.append(None)
        if values[0] != 3 or values[1] not in (0, None):
            raise ValueError("QR EXPOSURE")
        return dict(
            device=device, exposure_us=None, auto_exposure=True,
            auto_frame_rate=False if values[1] == 0 else None
        )
    finally:
        os.close(fd)
