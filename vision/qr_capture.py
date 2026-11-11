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
    """设置并回读扫码曝光；默认2ms，环境变量设0可恢复自动曝光。"""
    import fcntl

    device = "/dev/video%d" % camera if isinstance(camera, int) else str(camera)
    if not (device.startswith("/dev/video") or device.startswith("/dev/v4l/by-path/")):
        raise ValueError("QR USB REQUIRED")
    exposure_us = int(os.getenv("SWUST_QR_EXPOSURE_US", "2000"))
    if exposure_us < 0 or exposure_us % 100:
        raise ValueError("QR EXPOSURE requires 100us units")
    manual = exposure_us > 0
    controls = [(EXPOSURE_AUTO, 1 if manual else 3), (EXPOSURE_AUTO_PRIORITY, 0)]
    if manual:
        controls.append((EXPOSURE_ABSOLUTE, exposure_us // 100))
    fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    try:
        for control, value in controls:
            try:
                fcntl.ioctl(fd, SET_CONTROL, struct.pack("Ii", control, value))
            except OSError as exc:
                # 部分960p相机不提供自动降帧开关；自动曝光本身仍必须成功。
                if control != EXPOSURE_AUTO_PRIORITY or exc.errno != errno.EINVAL:
                    raise
        values = []
        for control, expected in controls:
            data = bytearray(struct.pack("Ii", control, 0))
            try:
                fcntl.ioctl(fd, GET_CONTROL, data, True)
                values.append(struct.unpack("Ii", data)[1])
            except OSError as exc:
                if control != EXPOSURE_AUTO_PRIORITY or exc.errno != errno.EINVAL:
                    raise
                values.append(None)
        if values[0] != (1 if manual else 3) or values[1] not in (0, None) or (manual and values[2] != exposure_us // 100):
            raise ValueError("QR EXPOSURE")
        return dict(
            device=device, exposure_us=values[2] * 100 if manual else None, auto_exposure=not manual,
            auto_frame_rate=False if values[1] == 0 else None
        )
    finally:
        os.close(fd)


def configure_positioning_controls(device, white_balance=None, exposure_us=0):
    """定位相机通过V4L2设置并回读；GStreamer的capture.set不代理UVC控制。"""
    import fcntl
    if exposure_us < 0 or exposure_us % 100:
        raise ValueError('UVC EXPOSURE requires 100us units')
    controls = [(EXPOSURE_AUTO, 1 if exposure_us else 3)]
    if exposure_us:
        controls.append((EXPOSURE_ABSOLUTE, exposure_us // 100))
    if white_balance is not None:
        controls.extend([(0x0098090C, 0), (0x0098091A, int(white_balance))])
    fd = os.open(device, os.O_RDWR | os.O_NONBLOCK)
    try:
        for control, expected in controls:
            fcntl.ioctl(fd, SET_CONTROL, struct.pack("Ii", control, expected))
            value = bytearray(struct.pack("Ii", control, 0))
            fcntl.ioctl(fd, GET_CONTROL, value, True)
            actual = struct.unpack("Ii", value)[1]
            if actual != expected:
                raise ValueError("UVC CONTROL %x expected=%d actual=%d" % (control, expected, actual))
        return exposure_us or None
    finally:
        os.close(fd)
