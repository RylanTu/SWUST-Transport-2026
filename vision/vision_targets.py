"""Current material and station positioning. Coordinates stay on the saved map."""
import os
import json
import time
from pathlib import Path
import cv2
import numpy as np
from recognition import (RecognitionError, working_frame, material_top_circles, color_mask)
from material_circle_fast import target_circles, undistort_maps
from height_grasp import (solve as solve_height_grasp, target_height_mm as resolve_height_grasp,
                         pixel_at_reference_height, compensated_pose, pixel_for_body_xy_at_reference)
from station_ring import (find_station_center, load_station_target, fine_station_crop,
                         coarse_packet_center, station_coarse_packet, station_undistort)
from material_center_calibration import (center_bias, select_top_candidate, candidate_region_is_full)
from vision_protocol import MSG_POSITION, MSG_ERROR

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

def run_height_grasp_target(cameras, send, color, height_mm=None):
    """Locate a top circle on the undistorted frame and map its height.

    ``height_mm`` is the optional top height above ground. The STM32 packet and
    its configured gripper descent stays unchanged; only outgoing U/V move to
    the equivalent pixel on the MCU's compiled reference-height plane.
    """
    config=load_height_vision_config()
    target_height=resolve_height_grasp(config,color,height_mm)
    matrix=np.asarray(config['camera_matrix'],dtype=float)
    distortion=np.asarray(config['distortion'],dtype=float)
    capture=cameras.material()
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
            send('%04d%04d%s0'%(packet_u,packet_v,color),MSG_POSITION)
            return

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

def run_station_center(cameras, send, precision="coarse"):
    """
    检测粗加工区/暂存区三组同心圆的中间位。
    不做数字OCR：目标位1/2/3由STM32的机械位姿表决定。
    """
    fine = precision == "fine"
    try:
        target = load_station_target()
        calibration = load_height_vision_config()
    except (RecognitionError, OSError, ValueError, KeyError, TypeError) as exc:
        print('STATION target error:', exc)
        send('STATION TARGET', MSG_ERROR)
        return False
    width, height = (1920, 1080) if fine else (640, 480)
    try:
        capture=cameras.ring((width, height))
    except (RecognitionError, OSError, ValueError, cv2.error):
        send("camera_error", MSG_ERROR)
        return False
    stable_required = 2
    center_samples = []
    line_samples = []
    started = time.time()

    while time.time() - started < 8.0:
        ok, frame = capture.read()
        if not ok:
            time.sleep(0.03)
            continue
        try:
            frame=station_view(frame,fine,target,calibration)
        except RecognitionError as exc:
            print('STATION view error:', exc)
            send(str(exc), MSG_ERROR)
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
                send('STATION RANGE', MSG_ERROR)
                return False
            print('STATION %s middle ring U=%.2f V=%.2f target=%.1f,%.1f packet=%s' %
                  (precision, center[0], center[1], target[0], target[1], packet))
            send(packet, MSG_POSITION)
            return True

    print('STATION %s middle ring unavailable' % precision)
    send("000000004", MSG_POSITION)
    return False
