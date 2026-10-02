"""Serve the MCU's existing station packets from fresh shared camera frames.

This module only reports vision; the MCU uses the unchanged competition
alignment motion speeds and IMU logic. No second serial/camera owner exists.
"""
import time
import numpy as np
from recognition import make_frame, working_frame
from station_ring import (find_station_center, fine_station_crop,
                          station_coarse_packet, station_undistort)


def respond_station(port, command, get_frame, config, target, cancel, timeout=3):
    fine=command in ('8','0')
    start=time.monotonic();last_sequence=-1;samples=[];angles=[]
    while time.monotonic()-start<timeout and not cancel.is_set():
        item=get_frame(last_sequence)
        if item is None:
            time.sleep(.02);continue
        frame,sequence,captured_at=item
        last_sequence=sequence
        if captured_at<start:continue  # Never send a pre-move/frozen observation.
        if config and config.get('pixel_input')=='undistorted':
            frame=station_undistort(frame,config['camera_matrix'],config['distortion'])
        if fine:
            frame=fine_station_crop(frame,target)
        else:
            # Match the formal station_view path: coarse line/position uses
            # the full-field 640 view, fine refinement retains native pixels.
            # Passing native pixels here exposed laminate weave and made the
            # new web alignment disagree with its own live preview.
            frame=working_frame(frame)
        result=find_station_center(frame,fine=fine,target=target)
        if result is None:
            samples=[];angles=[];continue
        uv=np.array([result['u'],result['v']],dtype=float)
        angle=float(result.get('line_angle_deg',0))
        if samples and (np.linalg.norm(uv-samples[-1])>(12 if fine else 4) or
                        (not fine and abs(angle-angles[-1])>1.2)):
            samples=[];angles=[]
        samples.append(uv);angles.append(angle)
        if len(samples)<2:continue
        u,v=np.median(samples[-2:],axis=0)
        packet=(f'{int(round(float(u))):04d}{int(round(float(v))):04d}2' if fine else
                station_coarse_packet(dict(u=u,v=v,line_angle_deg=float(np.median(angles[-2:]))),target))
        port.write(make_frame('P',packet));port.flush()
        return dict(u=float(u),v=float(v),line_angle_deg=angle,fine=fine)
    port.write(make_frame('P','000000004'));port.flush()
    return None
