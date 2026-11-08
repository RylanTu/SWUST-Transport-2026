"""扫码相机原始 JPEG 采集。只复制压缩帧，不在 Jetson 重编码。"""
import os


def decode_jpeg(data):
    import cv2
    import numpy as np
    image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError('Invalid camera JPEG')
    return image


def open_task_camera(device):
    if os.getenv('SWUST_QR_NATIVE_MJPEG', '1' if os.name == 'posix' else '0') == '1':
        return MJPEGCapture(device)
    from recognition import open_camera
    return open_camera(device, group=None)


class MJPEGCapture:
    """沿用 read/release 所有权接口；appsink 使用有限缓冲和背压，不主动丢帧，读取有超时。"""
    def __init__(self, device):
        import gi
        gi.require_version('Gst', '1.0')
        from gi.repository import Gst
        Gst.init(None)
        self.gst = Gst
        # 属性单独设置，设备路径不能注入 pipeline 描述。
        self.pipeline = Gst.parse_launch(
            'v4l2src name=camera ! image/jpeg,width=1280,height=960,framerate=30/1 '
            '! appsink name=frames max-buffers=8 drop=false sync=false')
        self.pipeline.get_by_name('camera').set_property('device', str(device))
        self.sink = self.pipeline.get_by_name('frames')
        self.opened = True
        if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            self.release()
            raise OSError('QR MJPEG pipeline failed')
        print('QR_CAPTURE native MJPEG 1280x960@30', flush=True)

    def isOpened(self):
        return self.opened

    def read(self):
        if not self.opened:
            return False, None
        sample = self.sink.emit('try-pull-sample', self.gst.SECOND)
        if sample is None:
            return False, None
        buffer = sample.get_buffer()
        ok, mapped = buffer.map(self.gst.MapFlags.READ)
        if not ok:
            return False, None
        try:
            return True, bytes(mapped.data)
        finally:
            buffer.unmap(mapped)

    def release(self):
        if self.opened:
            self.opened = False
            self.pipeline.set_state(self.gst.State.NULL)
