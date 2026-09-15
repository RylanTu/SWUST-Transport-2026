"""Display the exact camera frame used by the existing recognition loop."""
import os
import cv2

WINDOW = 'SWUST camera live'
_opened = False


def show_frame(frame):
    global _opened
    if os.getenv('SWUST_CAMERA_PREVIEW', '1') == '0':
        return
    if not _opened:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, 960, 720)
        _opened = True
    cv2.imshow(WINDOW, frame)
    key = cv2.waitKey(1) & 0xff
    if key in (27, ord('q')):
        raise KeyboardInterrupt


def read_camera(capture):
    ok, frame = capture.read()
    if ok and frame is not None:
        show_frame(frame)
    return ok, frame
