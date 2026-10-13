"""Current material and station positioning. Coordinates stay on the saved map."""
import os
import json
import time
from pathlib import Path
import cv2
import numpy as np
from recognition import (RecognitionError, working_frame, material_top_circles, color_mask)
from material_circle_fast import target_circles, undistort_maps
from height_grasp import (GraspDistanceError, solve as solve_height_grasp, target_height_mm as resolve_height_grasp,
                         pixel_at_reference_height, compensated_pose, pixel_for_body_xy_at_reference)
from station_ring import (find_station_center, load_station_target, fine_station_crop,
                         coarse_packet_center, station_coarse_packet, station_undistort, save_station_failure,
                         station_joint_center, station_fine_packet, fine_station_roi)
from material_center_calibration import (center_bias, select_top_candidate, candidate_region_is_full)
from vision_protocol import MSG_POSITION, MSG_ERROR
from station_failure_writer import StationFailureWriter
from station_trace import StationTrace, StationTraceWriter

_station_failure_writer = None
_station_trace_writer = None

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

def run_height_grasp_target(cameras, send, color, height_mm=None, allowed_colors=None,
                            detector=material_top_circles, mask_fn=color_mask):
    """Locate a top circle on the undistorted frame and map its height.

    ``height_mm`` is the optional top height above ground. The STM32 packet and
    its configured gripper descent stays unchanged; only outgoing U/V move to
    the equivalent pixel on the MCU's compiled reference-height plane.
    """
    from raw_color_first import RAW_CENTER_FALLBACK_ENABLED, RAW_CENTER_FALLBACK_SECONDS
    started=time.monotonic()  # New request after the preceding raw/tray action.
    config=load_height_vision_config()
    capture=cameras.material()
    if allowed_colors:
        from raw_color_first import pending_circles
        allowed_colors=tuple(str(c) for c in allowed_colors)
        color=allowed_colors[0]
    tracked_colour=None
    search_state={}  # No search policy is carried into the next grasp request.
    target_height=resolve_height_grasp(config,color,height_mm)
    matrix=np.asarray(config['camera_matrix'],dtype=float)
    distortion=np.asarray(config['distortion'],dtype=float)
    # Identical to cv2.undistort for this fixed 640x480 calibration, but the
    # Cache across requests; a changed saved calibration invalidates the map.
    map_x,map_y=undistort_maps(matrix,distortion)
    capture_seconds=detect_seconds=0.0
    frame_count=empty_count=unstable_count=0
    outside_count=0
    last_outside_log=started-1
    previous=None
    centers=[]
    missed=0
    # Prefer a fresh stable circle. After 20 seconds use the corrected frame
    # centre, without claiming that its presence or colour was verified.
    while True:
        tick=time.monotonic()
        frame=cv2.remap(read_raw_frame(capture),map_x,map_y,cv2.INTER_LINEAR)
        capture_seconds+=time.monotonic()-tick
        frame_count+=1
        region_cache={}  # Rebuilt for every fresh image, including recovery.
        # All colours use the measured top-face size. Small red marks or a
        # large coloured ground rim must not become a grasp target.
        expected_radius=36
        tick=time.monotonic()
        fallback=bool(RAW_CENTER_FALLBACK_ENABLED) and time.monotonic()-started>=RAW_CENTER_FALLBACK_SECONDS
        if fallback:
            color=allowed_colors[0] if allowed_colors else color
            target_height=resolve_height_grasp(config,color,height_mm)
            rows=[dict(color=color,u=320.0,v=240.0,r=0.0,quality=0.0)]
            previous=None;centers=[]
        elif allowed_colors:
            rows=pending_circles(frame,allowed_colors,detector,mask_fn,
                                 expected_radius,previous,tracked_colour,missed,search_state)
            viable=[]
            for candidate in rows:
                candidate_colour=str(candidate['color'])
                if not candidate_region_is_full(frame,candidate,candidate_colour,mask_fn,region_cache):
                    continue
                try:
                    candidate_height=resolve_height_grasp(config,candidate_colour,height_mm)
                    bu,bv=center_bias(config,candidate_colour,candidate['u'],candidate['v'])
                    pose=compensated_pose(config,candidate['u']+bu,candidate['v']+bv,
                                          height_mm=candidate_height,input_undistorted=True)
                    if pose['correction_x_mm'] or pose['correction_y_mm']:
                        pu,pv=pixel_for_body_xy_at_reference(config,pose['x_mm'],pose['y_mm'])
                    else:
                        pu,pv=pixel_at_reference_height(config,candidate['u']+bu,candidate['v']+bv,candidate_height)
                    if not 0<=round(pu)<=639 or not 0<=round(pv)<=479:continue
                    solve_height_grasp(config,round(pu),round(pv))
                except GraspDistanceError:
                    outside_count+=1
                    continue  # Other pending colours may already be reachable.
                viable.append(candidate)
            rows=viable
        else:
            rows=target_circles(frame,color,detector,mask_fn,
                               expected_radius,previous,
                               force_full=missed>=2)
        detect_seconds+=time.monotonic()-tick
        if not rows:
            empty_count+=1
            centers=[]
            missed+=1
            if missed>=2: previous=None
            continue
        if allowed_colors and previous is not None:
            same_colour=[r for r in rows if str(r['color'])==tracked_colour]
            if same_colour:rows=same_colour
            else:previous=None;centers=[]
        if previous is not None:
            row=min(rows,key=lambda r:(r['u']-previous[0])**2+(r['v']-previous[1])**2)
            if (row['u']-previous[0])**2+(row['v']-previous[1])**2>8**2:
                centers=[]
                missed+=1
                if missed>=2: previous=None
                continue
        else:
            row=select_top_candidate(rows,config)
        if allowed_colors:
            color=str(row['color'])
            if color!=tracked_colour:
                centers=[];previous=None
            tracked_colour=color
            target_height=resolve_height_grasp(config,color,height_mm)
        if not fallback and not allowed_colors and not candidate_region_is_full(frame,row,color,mask_fn,region_cache):
            centers=[]
            missed+=1
            if missed>=2: previous=None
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
        if fallback or len(centers)>=2:
            averaged=np.mean(centers,axis=0)
            detected_u,detected_v=float(averaged[0]),float(averaged[1])
            bias_u,bias_v=(0.0,0.0) if fallback else center_bias(config,color,detected_u,detected_v)
            corrected_u,corrected_v=detected_u+bias_u,detected_v+bias_v
            try:
                solved=compensated_pose(config,corrected_u,corrected_v,height_mm=target_height,
                                        input_undistorted=True)
                if solved['correction_x_mm'] or solved['correction_y_mm']:
                    output_u,output_v=pixel_for_body_xy_at_reference(config,solved['x_mm'],solved['y_mm'])
                else:
                    output_u,output_v=pixel_at_reference_height(config,corrected_u,corrected_v,target_height)
                packet_u,packet_v=round(output_u),round(output_v)
                if not 0<=packet_u<=639 or not 0<=packet_v<=479:
                    # A visible edge target can map outside the MCU's pixel domain.
                    # Wait for an encodable observation; never clip the XY mapping.
                    outside_count+=1
                    now=time.monotonic()
                    if now-last_outside_log>=1:
                        print('RAW_SKIP color=%s reason=HEIGHT_PIXEL_RANGE detected=%.1f,%.1f encoded=%d,%d' %
                              (color,detected_u,detected_v,packet_u,packet_v),flush=True)
                        last_outside_log=now
                    previous=None; centers=[]
                    continue
                # Check what the unchanged MCU formula will calculate after pixel rounding.
                encoded=solve_height_grasp(config,packet_u,packet_v,input_undistorted=True)
            except GraspDistanceError as exc:
                # Wait for this colour to rotate into reach. Discard the old
                # seed so a different reachable position can be acquired.
                outside_count+=1
                now=time.monotonic()
                if now-last_outside_log>=1:
                    print('RAW_RETRY color=%s reason=PUSH_RANGE detail=%s' % (color,exc),flush=True)
                    last_outside_log=now
                previous=None; centers=[]; missed=0
                continue
            error=np.hypot(encoded['x_mm']-solved['x_mm'],encoded['y_mm']-solved['y_mm'])
            if error>2:
                raise RecognitionError('HEIGHT MAP ERROR')
            if fallback:
                print('RAW_CENTER_FALLBACK color=%s waited_s=%.1f UV=320,240 colour_verified=0' %
                      (color,time.monotonic()-started),flush=True)
            print('RAW circle: U=%.1f V=%.1f bias=%.1f,%.1f top=%.1f sent=%d,%d XY error=%.2f mm push=%.1f yaw=%.1f lift=%.1f' %
                  (detected_u,detected_v,bias_u,bias_v,target_height,packet_u,packet_v,error,
                   encoded['push_mm'],encoded['yaw_deg'],encoded['lift_mm']),flush=True)
            print('RAW_TIMING color=%s total_ms=%.0f frames=%d capture_ms=%.0f detect_ms=%.0f empty=%d unstable=%d outside=%d' %
                  (color,(time.monotonic()-started)*1000,frame_count,
                   capture_seconds*1000,detect_seconds*1000,empty_count,unstable_count,outside_count),flush=True)
            try:
                from material_center_calibration import queue_raw_observation
                queue_raw_observation(frame,dict(color=str(color),u=detected_u,v=detected_v,
                    source='timeout_center' if fallback else 'detected_circle',colour_verified=not fallback,
                    radius=float(row['r']),quality=float(row.get('quality',0)),
                    packet_u=int(packet_u),packet_v=int(packet_v),
                    push_mm=float(encoded['push_mm']),yaw_deg=float(encoded['yaw_deg'])),
                    str(Path(__file__).resolve().parent/'raw_target_captures'))
            except Exception as exc:
                print('RAW archive skipped:',exc,flush=True)
            # F identifies a response to a pending-colour request. Legacy
            # single-colour replies retain 0, so mixed program versions cannot
            # mistake a station/tray detection for this mode's raw grasp.
            send('%04d%04d%s%s'%(packet_u,packet_v,color,'F' if allowed_colors else '0'),MSG_POSITION)
            return


def station_view(frame, fine=False, target=(340.0, 140.0), calibration=None):
    """Correct native capture pixels before cropping or ring refinement."""
    if calibration is None:
        calibration=load_height_vision_config()
    try:
        if fine and frame.shape[:2] == (2464, 3264):
            roi = fine_station_roi(frame.shape, target)
            return station_undistort(frame, calibration['camera_matrix'], calibration['distortion'], roi=roi)
        frame=station_undistort(frame,calibration['camera_matrix'],calibration['distortion'])
    except (KeyError, ValueError, TypeError, cv2.error) as exc:
        raise RecognitionError('STATION TARGET' if fine and frame.shape[:2] == (2464, 3264) else 'STATION CALIBRATION') from exc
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

def run_station_center(cameras, send, precision="coarse", archive=False):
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
        capture = cameras.ring((width, height))
    except (RecognitionError, OSError, ValueError, cv2.error):
        send("camera_error", MSG_ERROR)
        return False
    if not capture.isOpened():
        send("camera_error", MSG_ERROR)
        return False
    stable_required = 2
    center_samples = []
    line_samples = []
    sample_kind = None
    search_samples = []
    started = time.time()
    last_frame = None
    frames_read = 0
    frames_detected = 0
    capture_seconds=view_seconds=detect_seconds=0.0
    blank_frames = 0
    no_ground_rings = False
    coarse_previous = None
    trace = None
    if archive:
        global _station_trace_writer
        if _station_trace_writer is None:
            _station_trace_writer = StationTraceWriter(os.getenv('SWUST_STACK_TRACE_ARCHIVE',
                str(Path(__file__).resolve().parent / 'stack_alignment_captures')))
        trace = StationTrace(_station_trace_writer, precision, target)

    while time.time() - started < 8.0:
        tick=time.monotonic()
        ok, frame = capture.read()
        capture_seconds+=time.monotonic()-tick
        if not ok:
            time.sleep(0.03)
            continue
        raw_frame = frame
        tick=time.monotonic()
        try:
            full_view=station_view(frame,False,target,calibration) if fine else None
            # Correct the full capture once; the fine ROI is a view of those
            # same native pixels, avoiding a second lens remap.
            frame=(fine_station_crop(full_view,target) if fine and full_view.shape[:2]==(2464,3264)
                   else station_view(frame,fine,target,calibration))
        except RecognitionError as exc:
            print('STATION view error:', exc)
            send(str(exc), MSG_ERROR)
            return False
        view_seconds+=time.monotonic()-tick
        last_frame = frame
        frames_read += 1
        diagnostics={}
        tick=time.monotonic()
        if fine:
            result=station_joint_center(full_view,frame,target,
                        previous=(center_samples[-1] if center_samples else None),
                        line_previous=coarse_previous,diagnostics=diagnostics)
        else:
            result=find_station_center(frame,fine=False,target=target,
                                       previous=coarse_previous,diagnostics=diagnostics)
        detect_seconds+=time.monotonic()-tick
        if trace is not None:
            trace.observe(raw_frame, full_view if fine else frame, frame, result, diagnostics)
        blank_frames = blank_frames+1 if diagnostics.get('ground_rings')==0 else 0
        if not fine and blank_frames>=3:
            no_ground_rings=True
            break
        if result is None:
            coarse_previous = None
            center_samples = []
            line_samples = []
            continue
        coarse_previous = result.get('line_circles') if fine else result.get('circles')
        frames_detected += 1
        kind = result.get('kind', 'center')
        identity=(kind,result.get('search_axis','x'))
        if identity != sample_kind:
            center_samples, line_samples, search_samples = [], [], []
        sample_kind = identity
        center = (float(result['u']), float(result['v']))

        # Several concentric edges can move the Hough centre by a few pixels.
        # Confirm the same physical ring across frames and use its median.
        # XY confirmation remains; visual line angle does not gate IMU alignment.
        if center_samples and (
                np.linalg.norm(np.array(center) - np.array(center_samples[-1])) > (12 if fine else 4)):
            center_samples = []
            line_samples = []
            search_samples = []
        center_samples.append(center)
        center_samples = center_samples[-stable_required:]
        line_samples.append(float(result['line_angle_deg']))
        line_samples = line_samples[-stable_required:]
        if kind == 'search':
            search_samples.append(float(result['search_mm']))
            search_samples = search_samples[-stable_required:]
        if len(center_samples) >= stable_required:
            # Preserve subpixel medians until the packet's origin shift is applied.
            center = tuple(float(value) for value in np.median(center_samples, axis=0))
            try:
                if kind == 'search':
                    packet = station_coarse_packet(dict(kind='search', search_axis=result.get('search_axis','x'),
                                                       search_mm=float(np.median(search_samples))))
                    print('STATION two-ring search packet=%s' % packet)
                    send(packet, MSG_POSITION)
                    if trace is not None: trace.finish('search', packet)
                    return True
                packet_center = tuple(int(round(value)) for value in center) if fine else coarse_packet_center(center, target)
                packet = (station_fine_packet(dict(u=center[0],v=center[1],
                                                 line_angle_deg=float(np.median(line_samples)))) if fine else
                          station_coarse_packet({'u': center[0], 'v': center[1],
                                                 'line_angle_deg': float(np.median(line_samples))}, target))
            except ValueError:
                send('STATION RANGE', MSG_ERROR)
                return False
            print('STATION %s middle ring U=%.2f V=%.2f target=%.1f,%.1f packet=%s' %
                  (precision, center[0], center[1], target[0], target[1], packet))
            print('STATION_TIMING precision=%s total_ms=%.0f frames=%d detected=%d capture_ms=%.0f correction_ms=%.0f detect_ms=%.0f' %
                  (precision,(time.time()-started)*1000,frames_read,frames_detected,
                   capture_seconds*1000,view_seconds*1000,detect_seconds*1000),flush=True)
            send(packet, MSG_POSITION)
            if trace is not None: trace.finish('accepted', packet)
            return True

    print('STATION %s middle ring unavailable' % precision)
    send("000000004N" if no_ground_rings else "000000004", MSG_POSITION)
    if trace is not None: trace.finish('unavailable')
    # Archive independently: replying first alone still blocked the next request.
    global _station_failure_writer
    if _station_failure_writer is None:
        _station_failure_writer = StationFailureWriter(save_station_failure)
    _station_failure_writer.submit(last_frame, dict(
        precision=precision, target=list(target), frames_read=frames_read,
        frames_detected=frames_detected, stable_frames=len(center_samples),
        reason='no_ground_ring' if no_ground_rings else ('unstable' if frames_detected else 'no_valid_ring'),
        captured_at=time.time()), os.getenv('SWUST_STATION_FAILURE_ARCHIVE',
            str(Path(__file__).resolve().parent / 'station_failure_captures')))
    return False
