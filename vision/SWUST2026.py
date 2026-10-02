"""Jetson production vision service using shared recognition and mapping modules."""
import os
import sys
import subprocess
import serial
import cv2
import numpy as np
import time 
import threading
import re
from collections import defaultdict, deque
from qr_capture import configure_qr_exposure
from material_circle_fast import target_circles, undistort_maps
try:
    from pyzbar.pyzbar import decode
except (ImportError, OSError):
    decode = None  # New QR recognizer can use OpenCV without ZBar.
from pathlib import Path
from height_grasp import (solve as solve_height_grasp,
                          target_height_mm as resolve_height_grasp,
                          pixel_at_reference_height, compensated_pose,
                          pixel_for_body_xy_at_reference)
from station_ring import (find_station_center, load_station_target,
                          fine_station_crop, coarse_packet_center,
                          station_coarse_packet, station_undistort)
from material_center_calibration import (center_bias, select_top_candidate,
                                         candidate_region_is_full)

# Shared recognition: service and web use identical algorithms.
import json
from recognition import (
    KINDS,
    COLORS,
    RecognitionError,
    ColorCalibration,
    color_point_scores,
    COLOR_CALIBRATION,
    color_mask,
    apply_camera_controls,
    material_top_circles,
    working_frame,
    open_camera,
    task_valid,
    make_frame,
    crop_roi,
    StableResult,
    result,
    barcode_views,
    read_codes,
    read_moving_task_qr,
    read_shape,
    read_color,
    read_text,
    ObjectModel,
    Recognizer,
    scan_camera,
    archive_result)

A = list("156+123+516+231")  # 15字符任务码缓存
C_1 = None  
C_2 = None  
C_1_loop2 = None
C_2_loop2 = None
cap=None
cap2=None
task_cap=None
roi_params_dingxin=(160,140,320,210)
roi_params = (220,120,200, 140)   # 正下方A3    c1
roi_params1 = (150,300,160,160)  # 左下角A1
roi_params2 = (330, 300, 160,160) # 右下角A2
roi_param_zhuazi=(210,300,220,160)#爪子

ser = serial.Serial(
    port='/dev/ttyUSB0',      # 根据你的STM32实际端口进行修改
    baudrate=9600,            # 设置波特率为9600
    bytesize=serial.EIGHTBITS, # 数据位为8
    stopbits=serial.STOPBITS_ONE,  # 停止位为1
    parity=serial.PARITY_NONE,     # 校验位为None 
    timeout=0.1
)

FRAME_HEAD = 0xFF
FRAME_TAIL = 0xFE
FRAME_PAYLOAD_SIZE = 15

MSG_TASK = ord('Q')
MSG_POSITION = ord('P')
MSG_VERIFY = ord('V')
MSG_STATUS = ord('S')
MSG_ERROR = ord('E')

# 颜色编号：红1、黄2、蓝3、绿4、黑5、浅蓝6。
# 这些是保守初值，比赛现场应使用采样图调整。

def reboot_jetson():
    """Reboot the device on the parked STM32 maintenance command."""
    print('收到Jetson整机重启指令', flush=True)
    try:
        send_data('rebooting', MSG_STATUS)
        ser.flush()
        subprocess.run(['/bin/systemctl', 'reboot'], check=True, timeout=10)
    except (OSError, subprocess.SubprocessError) as error:
        print('Jetson重启失败: %s' % error, flush=True)
        send_data('REBOOT FAILED', MSG_ERROR)


def restart_program():
    """
    退出当前程序并在20秒后重新启动
    """
    print("接收到数字指令0，程序将在20秒后重新启动...")
    time.sleep(20)
    python = sys.executable
    os.execl(python, python, *sys.argv)



def _infer_message_type(data):
    if re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", data):
        return MSG_TASK
    if data == "987654321":
        return MSG_VERIFY
    if re.fullmatch(r"\d{9,}", data):
        return MSG_POSITION
    return MSG_ERROR




def send_data(data, message_type=None):
    """
    发送固定长度帧：FF | TYPE | DATA[15] | XOR | FE。
    """
    if message_type is None:
        message_type = _infer_message_type(data)
    encoded = data.encode('ascii', errors='replace')[:FRAME_PAYLOAD_SIZE]
    payload = encoded.ljust(FRAME_PAYLOAD_SIZE, b'\x00')
    checksum = message_type
    for value in payload:
        checksum ^= value
    data_packet = bytes([FRAME_HEAD, message_type]) + payload + bytes([checksum, FRAME_TAIL])
    ser.write(data_packet)
    print(f"发送: {data_packet}") 



_serial_pending = ''


def receive_data():
    """非阻塞式接收数据"""
    global _serial_pending
    if ser.in_waiting > 0:
        _serial_pending += ser.readline().decode('ascii', errors='ignore')
    _serial_pending = _serial_pending.lstrip('\r\n ')
    if _serial_pending.startswith('~'):
        if '\n' not in _serial_pending:
            if len(_serial_pending) > 32:
                _serial_pending = ''
            return None
        data, _serial_pending = _serial_pending.split('\n', 1)
        return data.strip()
    if _serial_pending:
        if _serial_pending.startswith('e') and len(_serial_pending) < 3:
            return None
        count = 3 if _serial_pending.startswith('end') else 1
        data, _serial_pending = _serial_pending[:count], _serial_pending[count:]
        return data
    return None



def wait_and_receive_data():
    """等待1秒钟接收15字符任务码"""
    global A
    start_time = time.time()
    while time.time() - start_time < 1:
        data = receive_data()
        if data and len(data) == 15:
            A = list(data)
            print(f"接收到的数据: {data}")
            print(f"已存储到数组A: {A}")
            return
    print("等待1秒钟未接收到数据，重新开始...")



# 获取颜色名称（共享函数）
def get_color_name(bgr_val):
    """
    根据BGR值判断颜色，仅支持红、绿、蓝三种颜色。
    """
    pixel = np.uint8([[bgr_val]])
    hsv = cv2.cvtColor(pixel, cv2.COLOR_BGR2HSV)[0, 0]
    code = classify_hsv_roi(pixel)
    names = {"1": "Red", "2": "Yellow", "3": "Blue",
             "4": "Green", "5": "Black", "6": "LightBlue"}
    return names.get(code, "Unknown"), code




def classify_hsv_roi(bgr_roi, shape_mask=None, min_coverage=0.04, group='material'):
    """在指定ROI内进行六色分类，shape_mask可用于排除背景。"""
    if bgr_roi is None or bgr_roi.size == 0:
        return "0"
    hsv = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)
    if shape_mask is None:
        shape_mask = np.full(hsv.shape[:2], 255, dtype=np.uint8)
    valid_pixels = max(1, cv2.countNonZero(shape_mask))
    scores = {}
    for code in COLOR_CALIBRATION.ranges(group):
        combined = color_mask(hsv, code, group)
        scores[code] = cv2.countNonZero(cv2.bitwise_and(combined, shape_mask))
    ranked = sorted(scores, key=scores.get, reverse=True)
    code, second = ranked[:2]
    return code if scores[code]/valid_pixels >= min_coverage and (scores[code]-scores[second])/valid_pixels >= 0.02 else "0"


    


    
def prepare_raw_camera(reopen=False):
    """Open the configured material camera independently of the preceding QR scan."""
    global cap
    if reopen and cap is not None:
        cap.release()
    if reopen or cap is None or not cap.isOpened():
        cap = open_camera('/dev/video0', cv2.CAP_V4L2, group='material')
        # Let Argus auto exposure settle once, then reuse the live capture.
        if cap.isOpened():
            for _ in range(12):
                ok,frame=cap.read()
                if not ok or frame is None: raise RecognitionError('FRAME ERROR')
    if not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')


def read_raw_frame(capture):
    if capture is None or not capture.isOpened():
        raise RecognitionError('CAMERA ERROR')
    ok, frame = capture.read()
    if not ok or frame is None:
        raise RecognitionError('FRAME ERROR')
    if frame.shape[:2] in ((1080,1920),(2464,3264)):
        return working_frame(frame)
    if frame.shape[:2] != (480, 640):
        raise RecognitionError('RAW FRAME SIZE')
    return frame


def load_height_vision_config():
    """Use the saved, verified ground map for every raw-zone request."""
    path = Path(os.getenv('SWUST_GEOMETRY_CONFIG',
                str(Path(__file__).resolve().parent/'calibration_workflow.json')))
    try:
        data=json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError, TypeError) as exc:
        raise RecognitionError('RAW NEED CAL') from exc
    config=data.get('height_grasp')
    if (not config or config.get('mapping_source')!='measured_plane' or
            config.get('pixel_input')!='undistorted' or not data.get('plane')):
        raise RecognitionError('RAW NEED CAL')
    return config


def run_height_grasp_target(color, height_mm=None):
    """Locate a top circle on the undistorted frame and map its height.

    ``height_mm`` is the optional top height above ground. The STM32 packet and
    its configured gripper descent stays unchanged; only outgoing U/V move to
    the equivalent pixel on the MCU's compiled reference-height plane.
    """
    config=load_height_vision_config()
    target_height=resolve_height_grasp(config,color,height_mm)
    matrix=np.asarray(config['camera_matrix'],dtype=float)
    distortion=np.asarray(config['distortion'],dtype=float)
    prepare_raw_camera()
    capture=cap
    # Identical to cv2.undistort for this fixed 640x480 calibration, but the
    # Cache across requests; a changed saved calibration invalidates the map.
    map_x,map_y=undistort_maps(matrix,distortion)
    started=time.monotonic()
    capture_seconds=detect_seconds=0.0
    frame_count=empty_count=unstable_count=0
    previous=None
    centers=[]
    missed=0
    # The rotating material may take longer than a fixed timeout to enter view.
    # Wait for this colour's stable top circle; never reuse a previous position.
    while True:
        tick=time.monotonic()
        frame=cv2.remap(read_raw_frame(capture),map_x,map_y,cv2.INTER_LINEAR)
        capture_seconds+=time.monotonic()-tick
        frame_count+=1
        # The yellow cylinder side can form a larger circle when the scene is dim.
        # Keep yellow on the tested top-face radius; other colours retain their
        # existing unconstrained radius search.
        expected_radius=36 if str(color)=='2' else None
        tick=time.monotonic()
        rows=target_circles(frame,color,material_top_circles,color_mask,
                           expected_radius,previous,
                           force_full=missed>0 and missed%4==0)
        detect_seconds+=time.monotonic()-tick
        if not rows:
            empty_count+=1
            centers=[]
            missed+=1
            if missed>=6: previous=None
            continue
        if previous is not None:
            row=min(rows,key=lambda r:(r['u']-previous[0])**2+(r['v']-previous[1])**2)
            if (row['u']-previous[0])**2+(row['v']-previous[1])**2>8**2:
                centers=[]
                missed+=1
                if missed>=6: previous=None
                continue
        else:
            row=select_top_candidate(rows,config)
        if not candidate_region_is_full(frame,row,color,color_mask):
            centers=[]
            missed+=1
            if missed>=6: previous=None
            continue
        missed=0
        uv=np.array([row['u'],row['v']],dtype=float)
        if previous is not None and np.linalg.norm(uv-previous)<=3:
            centers.append(uv)
        else:
            unstable_count+=1
            centers=[uv]
        previous=uv
        # Colour, full top face and circle geometry are already checked above.
        # Two adjacent stable centres avoid waiting through most of a turn.
        if len(centers)>=2:
            averaged=np.mean(centers,axis=0)
            detected_u,detected_v=float(averaged[0]),float(averaged[1])
            bias_u,bias_v=center_bias(config,color,detected_u,detected_v)
            corrected_u,corrected_v=detected_u+bias_u,detected_v+bias_v
            solved=compensated_pose(config,corrected_u,corrected_v,height_mm=target_height,
                                    input_undistorted=True)
            if solved['correction_x_mm'] or solved['correction_y_mm']:
                output_u,output_v=pixel_for_body_xy_at_reference(config,solved['x_mm'],solved['y_mm'])
            else:
                output_u,output_v=pixel_at_reference_height(config,corrected_u,corrected_v,target_height)
            packet_u,packet_v=round(output_u),round(output_v)
            if not 0<=packet_u<=639 or not 0<=packet_v<=479:
                raise RecognitionError('HEIGHT PIXEL ERROR')
            # Check what the unchanged MCU formula will calculate after pixel rounding.
            encoded=solve_height_grasp(config,packet_u,packet_v,input_undistorted=True)
            error=np.hypot(encoded['x_mm']-solved['x_mm'],encoded['y_mm']-solved['y_mm'])
            if error>2:
                raise RecognitionError('HEIGHT MAP ERROR')
            print('RAW circle: U=%.1f V=%.1f bias=%.1f,%.1f top=%.1f sent=%d,%d XY error=%.2f mm push=%.1f yaw=%.1f lift=%.1f' %
                  (detected_u,detected_v,bias_u,bias_v,target_height,packet_u,packet_v,error,
                   encoded['push_mm'],encoded['yaw_deg'],encoded['lift_mm']),flush=True)
            print('RAW_TIMING color=%s total_ms=%.0f frames=%d capture_ms=%.0f detect_ms=%.0f empty=%d unstable=%d' %
                  (color,(time.monotonic()-started)*1000,frame_count,
                   capture_seconds*1000,detect_seconds*1000,empty_count,unstable_count),flush=True)
            send_data('%04d%04d%s0'%(packet_u,packet_v,color),MSG_POSITION)
            return


def run_wukuaiyuanxin_1():
    """第一圈物块定标（普通圆形）- 单检测区域版"""
    global cap
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
    apply_camera_controls(cap, "material")
    
    # 用户配置参数
    
    # 进站偏差可让顶面靠近图像边缘；使用完整工作画面，保留原坐标标定。
    detection_area = [0, 0, 640, 480]
    # 完整传感器缩放后，当前顶面半径约37像素。
    circle_params = {'min_radius': 26, 'max_radius': 50, 'param1': 25, 'param2': 25}
    stability_settings = {
        'threshold': 4,
        'max_pixel_move': 8,
        'color_stable_threshold': 4,
        'color_confidence': 0.7
    }
    timeout_settings = {'timeout_ms': 100}
    kernel_size = 3
    
    # 初始化变量
    kernel = np.ones((kernel_size, kernel_size), np.uint8)
    stable_count = 0
    first_center = None
    last_detection_time = None
    color_history = []
    final_color = None
    last_radius = 0  # 添加radius变量存储
    last_color_code = None
    observations=[]
    identity_jump=False
    acquisition=[]
    acquisition_frames=0  # 添加color_code变量存储
    
    def detect_stacking_and_color(frame):
        nonlocal last_radius, last_color_code, identity_jump, acquisition_frames
        candidates=material_top_circles(frame,36)
        identity_jump=False
        if first_center is None:
            acquisition_frames+=1
            acquisition.extend(candidates)
            if acquisition_frames<3 or not acquisition:return None,None,None
            seed=min(acquisition,key=lambda row:row['v'])
            candidates=[row for row in candidates if row['color']==seed['color'] and
                (row['u']-seed['u'])**2+(row['v']-seed['v'])**2<=8**2]
        if first_center is not None:
            identity_jump=any(row['color']==last_color_code and
                (row['u']-first_center[0])**2+(row['v']-first_center[1])**2>8**2
                for row in candidates)
            candidates=[row for row in candidates if
                (row['u']-first_center[0])**2+(row['v']-first_center[1])**2<=8**2 and
                row['color']==last_color_code]
            candidates.sort(key=lambda row:(row['u']-first_center[0])**2+(row['v']-first_center[1])**2)
        if not candidates:return None,None,None
        row=candidates[0]
        center=(round(row['u']),round(row['v']))
        last_radius=round(row['r']);last_color_code=row['color']
        return f"{center[0]:04}{center[1]:04}{last_color_code}{last_radius:01}",center,last_color_code

    deadline=time.monotonic()+3
    while True:
        if time.monotonic()>=deadline: raise RecognitionError('RAW TIMEOUT')
        frame = read_raw_frame(cap)
        
        # 绘制检测区域
        x, y, w, h = detection_area
        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
        
        current_time = cv2.getTickCount()
        data, current_center, current_color = detect_stacking_and_color(frame)
        if identity_jump and not data: observations=[]
        observations.append(current_center if data else None)
        observations=observations[-8:]
        
        if data and current_color:
            last_detection_time = current_time
            color_history.append(current_color)
            
            if first_center is None:
                first_center = current_center
                stable_count = 1
            else:
                distance = np.sqrt((current_center[0] - first_center[0])**2 + 
                                 (current_center[1] - first_center[1])**2)
                if distance < stability_settings['max_pixel_move']:
                    stable_count += 1
                else:
                    stable_count = 1
                    first_center = current_center
                    color_history = []
            
            stable_count=sum(point is not None for point in observations)
            if len(color_history) >= stability_settings['color_stable_threshold']:
                color_counter = defaultdict(int)
                for color in color_history:
                    color_counter[color] += 1
                
                most_common_color = max(color_counter.items(), key=lambda x: x[1])[0]
                confidence = color_counter[most_common_color] / len(color_history)
                
                if confidence >= stability_settings['color_confidence']:
                    final_color = most_common_color
                    print(f"颜色识别稳定: {most_common_color} (置信度: {confidence:.2f})")
            
            if (stable_count >= stability_settings['threshold'] and 
                final_color is not None):
                # 使用保存的last_radius和last_color_code变量
                points=[point for point in observations if point is not None]
                current_center=tuple(int(round(value)) for value in np.median(points,axis=0))
                formatted_data = f"{current_center[0]:04}{current_center[1]:04}{final_color}{last_radius:01}"
                send_data(formatted_data)
                print(f"发送的物块数据: {formatted_data}")
                C_1 = final_color
                break
        else:
            # Restart consecutive confirmation but retain identity/radius.
            stable_count = 0
            observations = []
            color_history = []
            final_color = None
        
    
    pass  # Production runs without GUI.
    return C_1



def run_wukuaiyuanxin_2():
    """第一圈物块定标（普通圆形）- 单检测区域版"""
    global cap
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
    apply_camera_controls(cap, "material")
    
    # 用户配置参数
    
    # 任务3/4只返回转入物块的颜色，沿用1080p顶面尺寸并扩大微调容差。
    detection_area = [0, 0, 640, 480]
    circle_params = {'min_radius': 26, 'max_radius': 50, 'param1': 25, 'param2': 25}
    stability_settings = {
        'threshold': 15,
        'max_pixel_move': 10,
        'color_stable_threshold': 15,
        'color_confidence': 0.7
    }
    timeout_settings = {'timeout_ms': 1000}
    kernel_size = 3
    
    # 初始化变量
    kernel = np.ones((kernel_size, kernel_size), np.uint8)
    stable_count = 0
    first_center = None
    last_detection_time = None
    color_history = []
    final_color = None
    last_radius = 0  # 添加radius变量存储
    last_color_code = None  # 添加color_code变量存储
    
    def detect_stacking_and_color(frame):
        nonlocal last_radius, last_color_code
        x, y, w, h = detection_area
        roi_img = frame[y:y+h, x:x+w]
        
        gray = cv2.cvtColor(roi_img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (9, 9), 2, 2)
        
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, 1, 20,
            param1=circle_params['param1'],
            param2=circle_params['param2'],
            minRadius=circle_params['min_radius'],
            maxRadius=circle_params['max_radius']
        )
        
        if circles is not None:
            circles = np.uint16(np.around(circles))
            for i in circles[0, :]:
                center = (int(i[0]) + x, int(i[1]) + y)
                radius = int(i[2])
                last_radius = radius  # 保存半径值
                
                mask = np.zeros_like(gray)
                cv2.circle(mask, (i[0], i[1]), radius, 255, -1)
                hsv_img = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
                
                # 颜色识别逻辑
                red_mask = color_mask(hsv_img, '1', 'material')
                green_mask = color_mask(hsv_img, '4', 'material')
                blue_mask = color_mask(hsv_img, '3', 'material')
                
                # 形态学操作
                red_mask = cv2.erode(red_mask, kernel, iterations=1)
                red_mask = cv2.dilate(red_mask, kernel, iterations=2)
                green_mask = cv2.erode(green_mask, kernel, iterations=2)
                green_mask = cv2.dilate(green_mask, kernel, iterations=6)
                blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
                blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)
                
                # 计算颜色区域面积
                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))
                
                color_code = classify_hsv_roi(roi_img, mask)
                if color_code == "0":
                    return None, None, None
                
                last_color_code = color_code  # 保存颜色代码
                formatted_data = f"{center[0]:04}{center[1]:04}{color_code}{radius:01}"
                return formatted_data, center, color_code
        return None, None, None
    
    while True:
        frame = read_raw_frame(cap)
        
        # 绘制检测区域
        x, y, w, h = detection_area
        cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)
        
        current_time = cv2.getTickCount()
        data, current_center, current_color = detect_stacking_and_color(frame)
        
        if data and current_color:
            last_detection_time = current_time
            color_history.append(current_color)
            
            if first_center is None:
                first_center = current_center
                stable_count = 1
            else:
                distance = np.sqrt((current_center[0] - first_center[0])**2 + 
                                 (current_center[1] - first_center[1])**2)
                if distance < stability_settings['max_pixel_move']:
                    stable_count += 1
                else:
                    stable_count = 1
                    first_center = current_center
                    color_history = []
            
            if len(color_history) >= stability_settings['color_stable_threshold']:
                color_counter = defaultdict(int)
                for color in color_history:
                    color_counter[color] += 1
                
                most_common_color = max(color_counter.items(), key=lambda x: x[1])[0]
                confidence = color_counter[most_common_color] / len(color_history)
                
                if confidence >= stability_settings['color_confidence']:
                    final_color = most_common_color
                    print(f"颜色识别稳定: {most_common_color} (置信度: {confidence:.2f})")
            
            if (stable_count >= stability_settings['threshold'] and 
                final_color is not None):
                # 使用保存的last_radius和last_color_code变量
                formatted_data = f"{current_center[0]:04}{current_center[1]:04}{final_color}{last_radius:01}"
                #send_data(formatted_data)
                print(f"检测转过来的第二个物块数据: {formatted_data}")
                C_2 = final_color
                break
        else:
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000
                if elapsed_time > timeout_settings['timeout_ms']:
                    print("物块检测丢失，清除稳定状态后重新识别")
                    stable_count = 0
                    first_center = None
                    last_detection_time = None
                    color_history = []
                    final_color = None
        
    
    pass  # Production runs without GUI.
    return C_2




def run_wukuaiyuanxin_xuanzequyu(i, yanse):  ##第一圈物块定标（普通圆形）
    global cap
    # 新增颜色阈值定义（来自ceshi022001.py），增加红色阈值并合并
    kernel = np.ones((3, 3), np.uint8)
    
    if i == 1:
        roi_params_xuanze = (220, 120, 200, 140)   # 正下方A3
    elif i == 3:
        roi_params_xuanze = (80, 300, 200, 160)  # 左下角A1c
    elif i == 2:
        roi_params_xuanze = (320, 300, 200, 160) # 右下角A2
    elif i == 0:
        roi_params_xuanze = (210, 300, 220, 160) # 爪子识别区域
        
    def detect_stacking_and_color(frame, loop_radius=(35, 45), roi=roi_params_xuanze):
        """修改后的颜色识别逻辑"""
        roi_img = frame[roi[1]:roi[1] + roi[3], roi[0]:roi[0] + roi[2]]
        gray = cv2.cvtColor(roi_img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (9, 9), 2, 2)
        circles = cv2.HoughCircles(
            gray, 
            cv2.HOUGH_GRADIENT, 
            1, 
            20, 
            param1=25, 
            param2=25, 
            minRadius=loop_radius[0], 
            maxRadius=loop_radius[1]
        )

        if circles is not None:
            circles = np.uint16(np.around(circles))
            for i in circles[0, :]:
                center = (i[0] + roi[0], i[1] + roi[1])
                radius = i[2]

                # 使用HSV颜色空间进行颜色识别
                mask = np.zeros_like(gray)
                cv2.circle(mask, (i[0], i[1]), radius, 255, -1)
                hsv_img = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
                
                # 创建颜色掩膜，合并红色阈值
                red_mask = color_mask(hsv_img, '1', 'material')
                green_mask = color_mask(hsv_img, '4', 'material')
                blue_mask = color_mask(hsv_img, '3', 'material')

                # 形态学操作
                red_mask = cv2.erode(red_mask, kernel, iterations=1)
                red_mask = cv2.dilate(red_mask, kernel, iterations=2)
                green_mask = cv2.erode(green_mask, kernel, iterations=2)
                green_mask = cv2.dilate(green_mask, kernel, iterations=6)
                blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
                blue_mask = cv2.dilate(blue_mask, kernel, iterations=3)

                # 计算颜色区域面积
                red_area = cv2.countNonZero(cv2.bitwise_and(red_mask, mask))
                green_area = cv2.countNonZero(cv2.bitwise_and(green_mask, mask))
                blue_area = cv2.countNonZero(cv2.bitwise_and(blue_mask, mask))
                
                color_code = classify_hsv_roi(roi_img, mask)
                if color_code == "0":
                    return None, None

                formatted_data = f"{center[0]:04}{center[1]:04}{color_code}{radius:01}"
                return formatted_data, center
        return None, None

    # Release the preceding material capture before reopening.
    if cap is not None:
        cap.release()
    cap = open_camera("/dev/video0", cv2.CAP_V4L2, group="material")
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
        
    apply_camera_controls(cap, "material")
    stability_threshold = 20
    stable_count = 0
    last_center = None
    last_detection_time = None  # 记录上次成功检测的时间
    timeout_ms = 300  # 超时时间100毫秒

    while True:
        frame = read_raw_frame(cap)

        current_time = cv2.getTickCount()  # 获取当前时间戳
        data, current_center = detect_stacking_and_color(frame)

        if data and data[8] == yanse:  # 只有当颜色匹配时才处理
            last_detection_time = current_time  # 更新最后检测时间
            
            if last_center is not None:
                distance = np.sqrt((current_center[0] - last_center[0])**2 + 
                             (current_center[1] - last_center[1])**2)
                if distance < 10:
                    stable_count += 1
                else:
                    stable_count = 1  # 位置变化过大，重置计数
            else:
                stable_count = 1  # 第一次检测
            
            last_center = current_center
            
            if stable_count >= stability_threshold:
                send_data("987654321")
                print(f"判断物块颜色确实是{yanse}，稳定，发送的物块数据: 987654321")
                break
        else:
            # 检查是否超时（100ms内没有检测到）
            if last_detection_time is not None:
                elapsed_time = (current_time - last_detection_time) / cv2.getTickFrequency() * 1000  # 毫秒
                if elapsed_time > timeout_ms:
                    print("检测超时，跳过本次识别")
                    continue  # 跳过本次识别但不重置stable_count
            
            # 如果没有超时或者从未检测到过，保持stable_count不变
            # 注意：这里不重置stable_count = 0
        # 显示图像（可选）

    # 释放摄像头资源
    cap.release()
    pass  # Production runs without GUI.



def run_wukuaiyuanxin_A(expected_colors):
    global A1, A2, A3
    global cap
    
    # 颜色阈值定义
    kernel = np.ones((3, 3), np.uint8)

    def detect_color_only(frame, roi):
        """只检测颜色，不进行圆形识别"""
        try:
            roi_img = frame[roi[1]:roi[1]+roi[3], roi[0]:roi[0]+roi[2]]
            hsv_img = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
            
            # 颜色检测
            red_mask = color_mask(hsv_img, '1', 'material')
            green_mask = color_mask(hsv_img, '4', 'material')
            blue_mask = color_mask(hsv_img, '3', 'material')

            # 形态学操作
            red_mask = cv2.erode(red_mask, kernel, iterations=1)
            red_mask = cv2.dilate(red_mask, kernel, iterations=2)
            green_mask = cv2.erode(green_mask, kernel, iterations=2)
            green_mask = cv2.dilate(green_mask, kernel, iterations=5)
            blue_mask = cv2.erode(blue_mask, kernel, iterations=1)
            blue_mask = cv2.dilate(blue_mask, kernel, iterations=2)

            color_code = classify_hsv_roi(roi_img)
            if color_code == "0":
                return None, None

            formatted_data = f"00000000{color_code}00"  # X和Y坐标设为0，半径设为0
            return formatted_data, (0, 0)  # 返回固定中心点
        except Exception as e:
            raise RecognitionError('RAW COLOR ERROR') from e
        return None, None

    def stable_detect(roi, single_timeout_ms=200):
        """持续检测直到成功，每次检测尝试最多single_timeout_ms毫秒"""
        while True:
            start_time = cv2.getTickCount()
            detected = False
            
            # 单次检测循环
            while True:
                current_time = cv2.getTickCount()
                elapsed_time = (current_time - start_time) / cv2.getTickFrequency() * 1000
                
                # 检查是否超时
                if elapsed_time > single_timeout_ms:
                    print(f"单次检测超时 ({single_timeout_ms}ms)，重新开始检测")
                    break
                    
                frame = read_raw_frame(cap)
                    
                data, _ = detect_color_only(frame, roi)
                
                if data:
                    print(f"发送的物块数据: {data}")
                    print(f"本次检测时间为: {elapsed_time}ms")
                    elapsed_time=0
                    return data[8]  # 返回颜色代码
                    
                
                time.sleep(0.01)  # 适当的延迟防止CPU占用过高

    # 主流程
    if cap is None or not cap.isOpened():
        raise RecognitionError('CAMERA ERROR')
        
    try:
        apply_camera_controls(cap, "material")

        # 检测A1和A2，直到成功为止
        A1 = stable_detect(roi_params1)
        time.sleep(0.1)
        A2 = stable_detect(roi_params2)
        
        # 如果颜色相同则重新检测一次
        if A1 == A2:
            print("两个区域颜色相同，重新检测...")
            time.sleep(0.2)
            A1 = stable_detect(roi_params1)
            time.sleep(0.1)
            A2 = stable_detect(roi_params2)
        
        # 转盘上为当前批次的三种颜色，用任务码集合排除第三种。
        all_colors = set(expected_colors)
        detected_colors = {A1, A2}
        remaining_colors = all_colors - detected_colors
        A3 = remaining_colors.pop() if len(remaining_colors) == 1 else None
        
        return A1, A2, A3
        
    except KeyboardInterrupt:
        print("检测被用户中断")
        return None, None, None
    except Exception as e:
        print(f"主流程发生错误: {e}")
        return None, None, None
    finally:
        pass  # Production runs without GUI.


        
def main_logic_loop1():
    global C_1, C_2
    global INDEX
    global INDEX1
    global INDEX2
    """完整主逻辑（来自ceshi1.py改进）"""
    #A1=run_wukuaiyuanxin_A1()
    #A2=run_wukuaiyuanxin_A2()
    #A3=run_wukuaiyuanxin_A3()
    A1,A2,A3=run_wukuaiyuanxin_A(A[0:3])
    print(f"快速扫描结果 - A1:{A1},A2: {A2}, A3: {A3}")
    # 判断旋转方向
    is_clockwise = (A1 == C_1)
    B = [A3, A2, A1] if is_clockwise else [A3, A2, A1]
    B1 = [A2, A1, A3] if is_clockwise else [A1, A3, A2]
    B2 = [A1, A3, A2] if is_clockwise else [A2, A1, A3]
    for index,element in enumerate(B):
        if element ==A[0]:
            print(f"任务码的第一个数字在位置{index+1}")
            INDEX=index+1
    for index1,element1 in enumerate(B1):
        if element1 ==A[1]:
            print(f"任务码的第二个数字在位置{index1+1}")
            INDEX1=index1+1
    for index2,element2 in enumerate(B2):
        if element2 ==A[2]:
            print(f"任务码的第三个数字在位置{index2+1}")
            INDEX2=index2+1
    print(f"当前B数组: {B}，旋转方向:逆时针") if is_clockwise else print(f"当前B数组: {B}，旋转方向:顺时针")
    data=f"{INDEX}{INDEX1}{INDEX2}456789"
    send_data(data)
    print(f"已发送数据{INDEX}{INDEX1}{INDEX2}456789")



def LOOP1():
    global C_1,C_2
    C_2=run_wukuaiyuanxin_2()
    if C_1 != C_2:
        print("不相等，开始检测")
        main_logic_loop1()
    else:
        print("相等，开始循环")
        # 持续检测直到颜色变化
        while True:
            C_2=run_wukuaiyuanxin_2()
            if C_2 is not None and C_2 != C_1:
                print("不相等，开始检测")
                main_logic_loop1()
                break
            time.sleep(0.1)  # 降低CPU占用



def main_logic_loop2():
    global C_1_loop2, C_2_loop2
    global INDEX_loop2
    global INDEX1_loop2
    global INDEX2_loop2
    """完整主逻辑（来自ceshi1.py改进）"""
    #A1=run_wukuaiyuanxin_A1()
    #A2=run_wukuaiyuanxin_A2()
    #A3=run_wukuaiyuanxin_A3()
    A1,A2,A3=run_wukuaiyuanxin_A(A[8:11])
    print(f"快速扫描结果 - A1:{A1},A2: {A2}, A3: {A3}")
    # 判断旋转方向
    is_clockwise = (A1 == C_1_loop2)
    B = [A3, A2, A1] if is_clockwise else [A3, A2, A1]
    B1 = [A2, A1, A3] if is_clockwise else [A1, A3, A2]
    B2 = [A1, A3, A2] if is_clockwise else [A2, A1, A3]
    for index,element in enumerate(B):
        if element ==A[8]:
            print(f"任务码的第一个数字在位置{index+1}")
            INDEX_loop2=index+1
    for index1,element1 in enumerate(B1):
        if element1 ==A[9]:
            print(f"任务码的第二个数字在位置{index1+1}")
            INDEX1_loop2=index1+1
    for index2,element2 in enumerate(B2):
        if element2 ==A[10]:
            print(f"任务码的第三个数字在位置{index2+1}")
            INDEX2_loop2=index2+1
    print(f"当前B数组: {B}，旋转方向:逆时针") if is_clockwise else print(f"当前B数组: {B}，旋转方向:顺时针")
    data=f"{INDEX_loop2}{INDEX1_loop2}{INDEX2_loop2}456789"
    send_data(data)
    print(f"已发送数据{INDEX_loop2}{INDEX1_loop2}{INDEX2_loop2}456789")



def LOOP2():
    global C_1_loop2,C_2_loop2
    C_2_loop2=run_wukuaiyuanxin_2()
    if C_1_loop2 != C_2_loop2:
        print("不相等，开始检测")
        main_logic_loop2()
    else:
        print("相等，开始循环")
        # 持续检测直到颜色变化
        while True:
            C_2_loop2=run_wukuaiyuanxin_2()
            if C_2_loop2 is not None and C_2_loop2 != C_1_loop2:
                print("不相等，开始检测")
                main_logic_loop2()
                break
            time.sleep(0.1)  # 降低CPU占用


















def station_view(frame, fine=False, target=(340.0, 140.0), calibration=None):
    """Correct native capture pixels before cropping or ring refinement."""
    if calibration is None:
        calibration=load_height_vision_config()
    try:
        frame=station_undistort(frame,calibration['camera_matrix'],calibration['distortion'])
    except (KeyError, ValueError, TypeError, cv2.error) as exc:
        raise RecognitionError('STATION CALIBRATION') from exc
    if frame.shape[:2] == (2464, 3264):
        if fine:
            try:
                return fine_station_crop(frame, target)
            except ValueError:
                raise RecognitionError('STATION TARGET')
        return frame  # Coarse Hough is small; edge fitting uses these native pixels.
    elif frame.shape[:2] != (1080, 1920):
        raise RecognitionError('STATION SIZE')
    return frame if fine else working_frame(frame,(640,480))


def run_station_center(precision="coarse"):
    """
    检测粗加工区/暂存区三组同心圆的中间位。
    不做数字OCR：目标位1/2/3由STM32的机械位姿表决定。
    """
    global cap, cap2
    fine = precision == "fine"
    try:
        target = load_station_target()
        calibration = load_height_vision_config()
    except (RecognitionError, OSError, ValueError, KeyError, TypeError) as exc:
        print('STATION target error:', exc)
        send_data('STATION TARGET', MSG_ERROR)
        return False
    width, height = (1920, 1080) if fine else (640, 480)
    material_source=os.getenv('SWUST_COLOR_CAMERA_MATERIAL','/dev/video0')
    ring_source=os.getenv('SWUST_COLOR_CAMERA_RING','/dev/video0')
    try:
        if material_source==ring_source:
            if cap2 is not None and cap2 is not cap and cap2.isOpened():
                cap2.release()
            prepare_raw_camera()
            cap2=cap
        else:
            if cap is not None and cap.isOpened():
                cap.release()
            if cap2 is None or not cap2.isOpened():
                cap2 = open_camera("/dev/video0", cv2.CAP_V4L2, group="ring", size=(width, height))
    except (RecognitionError, OSError, ValueError, cv2.error):
        send_data("camera_error", MSG_ERROR)
        return False
    if not cap2.isOpened():
        send_data("camera_error", MSG_ERROR)
        return False
    stable_required = 2
    center_samples = []
    line_samples = []
    started = time.time()

    while time.time() - started < 8.0:
        ok, frame = cap2.read()
        if not ok:
            time.sleep(0.03)
            continue
        try:
            frame=station_view(frame,fine,target,calibration)
        except RecognitionError as exc:
            print('STATION view error:', exc)
            send_data(str(exc), MSG_ERROR)
            return False
        result = find_station_center(frame, fine=fine, target=target,
                                     previous=center_samples[-1] if fine and center_samples else None)
        if result is None:
            center_samples = []
            line_samples = []
            continue
        center = (float(result['u']), float(result['v']))

        # Several concentric edges can move the Hough centre by a few pixels.
        # Confirm the same physical ring across frames and use its median.
        if center_samples and (
                np.linalg.norm(np.array(center) - np.array(center_samples[-1])) > (12 if fine else 4)
                or (not fine and abs(float(result['line_angle_deg']) - line_samples[-1]) > 1.2)):
            center_samples = []
            line_samples = []
        center_samples.append(center)
        center_samples = center_samples[-stable_required:]
        if not fine:
            line_samples.append(float(result['line_angle_deg']))
            line_samples = line_samples[-stable_required:]
        if len(center_samples) >= stable_required:
            # Preserve subpixel medians until the packet's origin shift is applied.
            center = tuple(float(value) for value in np.median(center_samples, axis=0))
            try:
                packet_center = tuple(int(round(value)) for value in center) if fine else coarse_packet_center(center, target)
                packet = (f"{packet_center[0]:04}{packet_center[1]:04}2" if fine else
                          station_coarse_packet({'u': center[0], 'v': center[1],
                                                 'line_angle_deg': float(np.median(line_samples))}, target))
            except ValueError:
                send_data('STATION RANGE', MSG_ERROR)
                return False
            print('STATION %s middle ring U=%.2f V=%.2f target=%.1f,%.1f packet=%s' %
                  (precision, center[0], center[1], target[0], target[1], packet))
            send_data(packet, MSG_POSITION)
            return True

    print('STATION %s middle ring unavailable' % precision)
    send_data("000000004", MSG_POSITION)
    return False




def run_recognition(command, task_only=False):
    """Bounded recognition request; never commands arm/chassis motion."""
    global A, cap, cap2
    replied = [False]
    started = time.monotonic()

    def reply_task(found, evidence):
        global A
        A = list(found['value'])
        ser.write(make_frame('Q', found['value']))
        replied[0] = True
        print('QR_REPLY value=%s elapsed=%.3fs size=%s' %
              (found['value'], time.monotonic()-started, getattr(evidence, 'shape', None)), flush=True)
    for camera in (cap, cap2):
        if camera is not None and camera.isOpened():
            camera.release()
    try:
        roi_text = os.getenv("SWUST_RECOGNITION_ROI", "")
        roi = tuple(int(v) for v in roi_text.split(",")) if roi_text else None
        if roi is not None and len(roi) != 4:
            raise RecognitionError("ROI ERROR")
        camera = os.getenv("SWUST_RECOGNITION_CAMERA", "/dev/video1")
        capture = globals().get('task_cap') if task_only else None
        found, frame = scan_camera(
            command, int(camera) if camera.isdigit() else camera, roi,
            model_config=os.getenv("SWUST_3D_MODEL_CONFIG"),
            language=os.getenv("SWUST_OCR_LANGUAGE", "eng+chi_sim"), task_only=task_only,
            on_result=reply_task if task_only else None, capture=capture)
        if task_only:
            if not replied[0]:
                reply_task(found, frame)
            # Evidence storage must not delay motion or invalidate a sent task.
            try:
                archive_result(found, frame, os.getenv("SWUST_RECOGNITION_ARCHIVE",
                               str(Path(__file__).resolve().parent / "recognition_runs")))
            except (RecognitionError, OSError, ValueError, cv2.error) as exc:
                print("Task archive error:", exc)
            return True
        archive_result(found, frame, os.getenv("SWUST_RECOGNITION_ARCHIVE",
                       str(Path(__file__).resolve().parent / "recognition_runs")))
        ser.write(make_frame('Q' if task_only else command, found['value']))
        return True
    except (RecognitionError, OSError, ValueError, KeyError, cv2.error) as exc:
        print("Recognition error:", exc)
        if replied[0]:
            return True  # Camera teardown cannot retract an already-sent task.
        message = str(exc) if isinstance(exc, RecognitionError) else "RECOG ERROR"
        ser.write(make_frame('E', message))
        return False
    finally:
        warm_capture = globals().get('task_cap')
        if task_only and warm_capture is not None:
            warm_capture.release()
            globals()['task_cap'] = None




def run_erweima():
    return run_recognition('K', task_only=True)


def prepare_task_camera():
    """Open and warm the USB QR camera before the vehicle reaches the board."""
    global task_cap
    if task_cap is None or not task_cap.isOpened():
        camera = os.getenv("SWUST_RECOGNITION_CAMERA", "/dev/video1")
        try:
            configure_qr_exposure(int(camera) if camera.isdigit() else camera)
        except (OSError, ValueError) as exc:
            raise RecognitionError('QR EXPOSURE') from exc
        print('QR_EXPOSURE device=%s shutter=1/250 exposure_us=4000' % camera,
              flush=True)
        task_cap = open_camera(int(camera) if camera.isdigit() else camera, group=None)
        if not task_cap.isOpened():
            task_cap.release()
            task_cap = None
            raise RecognitionError('CAMERA ERROR')
        for _ in range(4):
            ok, frame = task_cap.read()
            if not ok or frame is None:
                task_cap.release()
                task_cap = None
                raise RecognitionError('FRAME ERROR')
    return task_cap


def task_scan_frame(frame):
    """Keep up to 48 decode-sized frames (~75 MB), rather than 48 full-HD frames."""
    height, width = frame.shape[:2]
    scale = min(1.0, 960.0 / width, 540.0 / height)
    if scale < 1.0:
        return cv2.resize(frame, (round(width*scale), round(height*scale)),
                          interpolation=cv2.INTER_AREA)
    return frame


class MovingTaskScanner:
    """Accept the first valid task frame while the car is moving."""
    def __init__(self):
        self.lock = threading.Lock()
        self.ready = threading.Condition()
        self.frames = deque(maxlen=48)
        self.captured = self.decoded = self.dropped = 0
        self.capture_thread = None
        self.decode_thread = None
        self.capture_done = False
        self.stop = threading.Event()
        self.value = None
        self.error = None

    def running(self):
        return ((self.capture_thread is not None and self.capture_thread.is_alive()) or
                (self.decode_thread is not None and self.decode_thread.is_alive()))

    def snapshot(self):
        with self.lock:
            return self.value, self.error

    def start(self, capture=None):
        if self.running():
            return False
        with self.lock:
            self.value = None
            self.error = None
        with self.ready:
            self.frames.clear()
            self.captured = self.decoded = self.dropped = 0
            self.capture_done = False
        self.stop.clear()
        self.decode_thread = threading.Thread(target=self._decode, daemon=True)
        self.capture_thread = threading.Thread(target=self._capture,
                                               args=(capture,), daemon=True)
        self.decode_thread.start()
        self.capture_thread.start()
        return True

    def _capture(self, capture):
        try:
            roi_text = os.getenv('SWUST_RECOGNITION_ROI', '')
            roi = tuple(int(v) for v in roi_text.split(',')) if roi_text else None
            if roi is not None and len(roi) != 4:
                raise RecognitionError('ROI ERROR')
            if capture is None:
                camera = os.getenv('SWUST_RECOGNITION_CAMERA', '/dev/video1')
                try:
                    configure_qr_exposure(int(camera) if camera.isdigit() else camera)
                except (OSError, ValueError) as exc:
                    raise RecognitionError('QR EXPOSURE') from exc
                capture = open_camera(int(camera) if camera.isdigit() else camera, group=None)
            if not capture.isOpened():
                raise RecognitionError('CAMERA ERROR')
            while not self.stop.is_set():
                ok, frame = capture.read()
                if not ok or frame is None:
                    if self.stop.is_set():
                        break
                    raise RecognitionError('FRAME ERROR')
                frame = task_scan_frame(crop_roi(frame, roi))
                # Continue decoding the captured window after the board leaves
                # view. Only the first valid task is needed, not 48 agreements.
                with self.ready:
                    self.captured += 1
                    if len(self.frames) == self.frames.maxlen:
                        self.dropped += 1
                    self.frames.append(frame)
                    self.ready.notify()
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            with self.lock:
                self.error = str(exc) if isinstance(exc, RecognitionError) else 'QR CAMERA'
            print('QR capture error:', exc, flush=True)
        finally:
            if capture is not None:
                capture.release()
            with self.ready:
                self.capture_done = True
                self.ready.notify_all()

    def _decode(self):
        try:
            last_report = time.monotonic()
            while True:
                with self.ready:
                    while not self.frames and not self.capture_done and not self.stop.is_set():
                        self.ready.wait(0.1)
                    if not self.frames:
                        return
                    frame = self.frames.popleft()
                # _capture has already cropped and resized the stored frame.
                found = read_moving_task_qr(frame)
                with self.ready:
                    self.decoded += 1
                    counts = (self.captured, self.decoded, len(self.frames), self.dropped)
                if time.monotonic()-last_report >= 2.0:
                    print('QR_SCAN captured=%d decoded=%d queued=%d dropped=%d' % counts,
                          flush=True)
                    last_report = time.monotonic()
                if found is None or not task_valid(found['value']):
                    continue
                with self.lock:
                    self.value = found['value']
                self.stop.set()
                print('QR_PREFETCH value=%s' % found['value'], flush=True)
                try:
                    archive_result(found, frame, os.getenv(
                        'SWUST_RECOGNITION_ARCHIVE',
                        str(Path(__file__).resolve().parent / 'recognition_runs')))
                except (RecognitionError, OSError, ValueError, cv2.error) as exc:
                    print('QR evidence error:', exc, flush=True)
                return
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            with self.lock:
                self.error = str(exc) if isinstance(exc, RecognitionError) else 'QR CAMERA'
            self.stop.set()
            print('QR decode error:', exc, flush=True)
        finally:
            self.stop.set()




def capture_calibration_points(group):
    """Sample the central color patch; screen displays results rather than video."""
    global cap, cap2
    for previous in (cap, cap2):
        if previous is not None and previous.isOpened():
            previous.release()
    source = os.getenv('SWUST_COLOR_CAMERA_'+group.upper(), '/dev/video0')
    capture = open_camera(int(source) if source.isdigit() else source, group=group, draft=True)
    if not capture.isOpened():
        capture.release()
        raise RecognitionError('CAMERA ERROR')
    points = []
    try:
        for _ in range(5):
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError('FRAME ERROR')
        controls = COLOR_CALIBRATION.draft['groups'][group]['controls']
        if not controls:
            exposure = capture.get(cv2.CAP_PROP_EXPOSURE)
            balance = capture.get(cv2.CAP_PROP_WB_TEMPERATURE)
            auto_exposure = capture.get(cv2.CAP_PROP_AUTO_EXPOSURE)
            auto_balance = capture.get(cv2.CAP_PROP_AUTO_WB)
            if np.isfinite(exposure) and exposure != 0:
                if capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25):
                    if capture.set(cv2.CAP_PROP_EXPOSURE, exposure):
                        controls['exposure'] = exposure
                    else:
                        capture.set(cv2.CAP_PROP_AUTO_EXPOSURE, auto_exposure)
            if np.isfinite(balance) and balance > 0:
                if capture.set(cv2.CAP_PROP_AUTO_WB, 0):
                    if capture.set(cv2.CAP_PROP_WB_TEMPERATURE, balance):
                        controls['white_balance'] = balance
                    else:
                        capture.set(cv2.CAP_PROP_AUTO_WB, auto_balance)
        deadline = time.monotonic()+5
        while len(points) < 12 and time.monotonic() < deadline:
            ok, frame = capture.read()
            if not ok:
                raise RecognitionError('FRAME ERROR')
            roi_text = os.getenv('SWUST_COLOR_ROI_'+group.upper(), '')
            if roi_text:
                roi = tuple(int(v) for v in roi_text.split(','))
                if len(roi) != 4:
                    raise RecognitionError('ROI ERROR')
            else:
                height, width = frame.shape[:2]
                w, h = max(10, width//5), max(10, height//5)
                roi = ((width-w)//2, (height-h)//2, w, h)
            patch = cv2.cvtColor(crop_roi(frame, roi), cv2.COLOR_BGR2HSV).reshape(-1, 3)
            points.append(patch[::max(1, len(patch)//200)].copy())
        if len(points) < 12:
            raise RecognitionError('CAL QUALITY')
        return np.concatenate(points)
    finally:
        capture.release()



def calibration_reply(sequence, event, group, code, quality=0, coverage=0, recognized='0'):
    # M payload: seqHEX4 event group color qualityDEC3 coverageDEC3 result/error.
    return make_frame('M', '{:04X}{}{}{}{:03d}{:03d}{}'.format(
        sequence, event, group, code, quality, coverage, recognized))



def handle_color_calibration(data):
    match = re.fullmatch(r'~([0-9A-Fa-f]{4})([1-9])([12])([0-6])', data)
    if match is None:
        return None
    sequence = int(match.group(1), 16)
    action, group_id, code = match.group(2, 3, 4)
    group = 'material' if group_id == '1' else 'ring'
    quality, coverage, recognized = 0, 0, '0'
    try:
        if action == '1':
            COLOR_CALIBRATION.begin()
            event = 'L' if COLOR_CALIBRATION.load_error else 'A'
        elif action == '5':
            COLOR_CALIBRATION.cancel()
            event = 'X'
        else:
            COLOR_CALIBRATION.require_active()
            if action == '4':
                COLOR_CALIBRATION.save()
                event = 'W'
            elif action == '6':
                COLOR_CALIBRATION.reset(group)
                event = 'D'
            elif code not in '123456':
                raise RecognitionError('CAL NO SAMPLE')
            elif action == '2':
                quality, coverage = COLOR_CALIBRATION.sample(group, code, capture_calibration_points(group))
                event = 'P'
            elif action == '3':
                quality, coverage, recognized = COLOR_CALIBRATION.preview(group, code, capture_calibration_points(group))
                event = 'T'
            else:
                quality, coverage = COLOR_CALIBRATION.tune(group, code, int(action)-7)
                event = action
        return calibration_reply(sequence, event, group_id, code, quality, coverage, recognized)
    except (RecognitionError, OSError, ValueError, KeyError, cv2.error) as exc:
        errors = {'CAMERA ERROR': '1', 'FRAME ERROR': '1', 'CONTROL ERROR': '1',
                  'CAL QUALITY': '2', 'CAL NOT ACTIVE': '3', 'CAL NO SAMPLE': '4',
                  'CAL VERIFY': '4', 'CAL CONFLICT': '6', 'CAL BUSY': '8', 'ROI ERROR': '9'}
        error = '5' if isinstance(exc, OSError) else errors.get(str(exc), '9')
        print('Color calibration error:', exc)
        return calibration_reply(sequence, 'E', group_id, code, recognized=error)



class SerialInterruptHandler:
    def __init__(self):
        self.running = True
        self.paused = False
        self.last_data_time = time.time()
        self.last_calibration_request = None
        self.last_calibration_reply = None
        self.task_scanner = MovingTaskScanner()
        self.task_requested = False
        self.task_scan_retries = 0

    def start_task_scan(self):
        global task_cap
        if self.task_scanner.running():
            return
        capture, task_cap = task_cap, None
        self.task_scanner.start(capture)

    def deliver_task_if_ready(self):
        global A
        if not self.task_requested:
            return
        value, error = self.task_scanner.snapshot()
        if value is not None:
            A = list(value)
            send_data(value, MSG_TASK)
            self.task_requested = False
        elif error is not None and not self.task_scanner.running():
            if self.task_scan_retries < 1:
                self.task_scan_retries += 1
                self.start_task_scan()
            else:
                send_data(error, MSG_ERROR)
                self.task_requested = False
    def handle_serial_data(self, data):
        if data.strip() == 'p':
            # STM32 sends this during its final turn. Warm the shared camera,
            # but do not measure a position until the chassis has stopped.
            self.last_data_time = time.time()
            try:
                if not COLOR_CALIBRATION.active:
                    prepare_raw_camera(reopen=False)
            except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
                print('CAM warmup:', str(exc), flush=True)
            return
        raw = data.strip() in ('2', 'a', '3', '4', '5', '6', 'b', 'c', 'j', 'k', 'l', 'm', 'n', 'o')
        if not raw:
            return self._handle_serial_data(data)
        try:
            if COLOR_CALIBRATION.active:
                send_data('CAL ACTIVE', MSG_ERROR)
                return
            prepare_raw_camera(reopen=False)
            print('RAW waiting:', data.strip(), flush=True)
            return self._handle_serial_data(data)
        except (RecognitionError, OSError, ValueError, TypeError, cv2.error) as exc:
            print('RAW error:', data.strip(), str(exc), flush=True)
            message = str(exc) if isinstance(exc, RecognitionError) else 'RAW ERROR'
            send_data(message, MSG_ERROR)
            if cap is not None:
                cap.release()

    def _handle_serial_data(self, data):
        """处理接收到的串口数据"""
        global cap, cap2, C_1, C_2, C_1_loop2, C_2_loop2
        global INDEX, INDEX1, INDEX2, INDEX_loop2, INDEX1_loop2, INDEX2_loop2
        data = data.strip()
        print(f"接收到: {data}")
        self.last_data_time = time.time()
        if data.startswith('~'):
            if data == self.last_calibration_request:
                reply = self.last_calibration_reply
            else:
                reply = handle_color_calibration(data)
                if reply is not None:
                    self.last_calibration_request = data
                    self.last_calibration_reply = reply
            if reply is not None:
                ser.write(reply)
        elif data == "!":
            reboot_jetson()
        elif data == "h":
            print("收到STM32视觉健康查询")
            send_data("ready", MSG_STATUS)
        elif data == "q":
            # Start capturing the approaching QR board before the QR waypoint.
            self.task_scan_retries = 0
            self.start_task_scan()
        elif data == "g":
            # STM32 sends this only after closed-loop raw alignment succeeds.
            for capture in (cap, cap2):
                if capture is not None and capture.isOpened():
                    capture.release()
            send_data("RAW PAUSED", MSG_STATUS)
            ser.flush()
            ser.close()
            self.paused = True
            print("RAW alignment complete; vision paused, UART/cameras released", flush=True)
        elif COLOR_CALIBRATION.active:
            send_data('CAL ACTIVE', MSG_ERROR)
        elif data in KINDS:
            run_recognition(data)
        elif data == "1":
            print('Task requested; use video frames already scanned', flush=True)
            value, error = self.task_scanner.snapshot()
            if value is None and not self.task_scanner.running():
                self.start_task_scan()
            self.task_requested = True
            self.deliver_task_if_ready()
        elif data in ('j','k','l','m','n','o'):
            index=ord(data)-ord('j')
            # Existing A stores triplets at 0..2 and 8..10 (9-byte task separator).
            task_index=index if index<3 else index+5
            run_height_grasp_target(A[task_index])
        elif data == "2":
            print(f"检测到任务2: 执行物块检测")
            C_1 = run_wukuaiyuanxin_1()
        elif data == "a":
            print(f"检测到任务2: 执行物块检测")
            C_1_loop2 = run_wukuaiyuanxin_1()
        elif data == "3":
            print(f"检测到任务2: 执行第一圈的转盘物块检测")
            LOOP1()
            if cap and cap.isOpened():
                cap.release()
        elif data == "4":
            print(f"检测到任务2: 执行第二圈的转盘物块检测")
            LOOP2()
            if cap and cap.isOpened():
                cap.release()
        elif data == "5":
            print(f"first loop已经抓完第一个物块，识别第二个物块是否稳定")
            if INDEX1 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX1, A[1])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[1])
        elif data == "6":
            print(f"first_loop已经抓完第二个物块，识别第三个物块是否稳定")
            if INDEX2 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX2, A[2])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[2])
        elif data == "b":
            print(f"second_loop已经抓完第一个物块，识别第二个物块是否稳定")
            if INDEX1_loop2 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX1_loop2, A[9])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[9])
        elif data == "c":
            print(f"second_loop已经抓完第二个物块，识别第三个物块是否稳定")
            if INDEX2_loop2 == 1:
                run_wukuaiyuanxin_xuanzequyu(INDEX2_loop2, A[10])
            else:
                run_wukuaiyuanxin_xuanzequyu(0, A[10])
        elif data == "7":
            run_station_center("coarse")
        elif data == "8":
            run_station_center("fine")
            if cap2 is not cap and cap2 and cap2.isOpened():
                cap2.release()
        elif data == "9":
            run_station_center("coarse")
        elif data == "0":
            run_station_center("fine")
            if cap2 is not cap and cap2 and cap2.isOpened():
                cap2.release()
        elif data == "d":
            print(f"进行色环检测的直线纠偏")
            #detect_boundary_line()
            send_data("000000000")
        elif data == "r":
            ser.close()
            restart_program()
            print(f"串口 {ser.port} 已打开")
            send_data("ready", MSG_STATUS)
            print("已发送987654321")
        elif data == "end":
            print(f"任务序列完成。")
            self.running = False
    def run(self):
        """主运行循环"""
        global task_cap
        if not ser.is_open:
            ser.open()
        if os.name == 'posix':
            try:
                prepare_task_camera()
                print("QR camera ready before departure", flush=True)
            except Exception as exc:
                print("QR camera prewarm failed; will retry at station:", exc, flush=True)
            try:
                prepare_raw_camera()
                print("Material camera ready before departure", flush=True)
            except Exception as exc:
                print("Material camera prewarm failed; will retry at station:", exc, flush=True)
        print(f"串口 {ser.port} 已打开")
        send_data("ready", MSG_STATUS)
        print("已发送ready")
        
        try:
            while self.running:
                if self.paused:
                    # Keep the service alive so Restart=always cannot reopen UART.
                    time.sleep(0.1)
                    continue
                # 使用中断机制检查串口数据
                data = receive_data()
                if data:
                    self.handle_serial_data(data)
                else:
                    # 没有数据时短暂休眠，减少CPU占用
                    time.sleep(0.01)
                self.deliver_task_if_ready()
                    
                # 检查长时间未收到数据的情况
                if time.time() - self.last_data_time > 300:  # 60秒无数据
                    print("警告: 300秒未收到任何数据，检查连接...")
                    self.last_data_time = time.time()
                    
        except KeyboardInterrupt:
            print("程序被用户终止")
        finally:
            ser.close()
            print(f"串口 {ser.port} 已关闭")
            # 释放所有摄像头资源
            if cap and cap.isOpened():
                cap.release()
            if cap2 and cap2.isOpened():
                cap2.release()
            if task_cap and task_cap.isOpened():
                task_cap.release()
            pass  # Production runs without GUI.


if __name__ == "__main__":
    handler = SerialInterruptHandler()
    handler.run()
