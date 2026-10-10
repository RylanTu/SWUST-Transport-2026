"""Serve the MCU's existing station packets from fresh shared camera frames.

This module only reports vision; the MCU uses the unchanged competition
alignment motion speeds and IMU logic. No second serial/camera owner exists.
"""
import time
import numpy as np
from recognition import make_frame, working_frame
from station_ring import (find_station_center, fine_station_crop,
                          station_coarse_packet, station_undistort, station_joint_center, station_fine_packet)


def respond_station(port, command, get_frame, config, target, cancel, timeout=3):
    fine=command in ('8','0')
    start=time.monotonic();last_sequence=-1;samples=[];angles=[];searches=[];identity=None;blank_frames=0
    while time.monotonic()-start<timeout and not cancel.is_set():
        item=get_frame(last_sequence)
        if item is None:
            time.sleep(.02);continue
        frame,sequence,captured_at=item
        last_sequence=sequence
        if captured_at<start:continue  # Never send a pre-move/frozen observation.
        if config and config.get('pixel_input')=='undistorted':
            frame=station_undistort(frame,config['camera_matrix'],config['distortion'])
        full_view=frame
        if fine:
            frame=fine_station_crop(frame,target)
        else:
            # Match formal detection: small Hough seeds, native ground-edge
            # refinement. Only unsupported capture shapes need normalization.
            if frame.shape[:2] not in ((2464,3264),(480,640)):
                frame=working_frame(frame)
        diagnostics={}
        result=(station_joint_center(full_view,frame,target,diagnostics=diagnostics) if fine else
                find_station_center(frame,fine=False,target=target,diagnostics=diagnostics))
        blank_frames=blank_frames+1 if diagnostics.get('ground_rings')==0 else 0
        if not fine and blank_frames>=3:
            port.write(make_frame('P','000000004N'));port.flush()
            return None
        if result is None:
            samples=[];angles=[];searches=[];continue
        current=(result.get('kind','center'),result.get('search_axis','x'))
        if current!=identity:
            samples=[];angles=[];searches=[]
        identity=current
        uv=np.array([result['u'],result['v']],dtype=float)
        angle=float(result.get('line_angle_deg',0))
        # Only XY stability gates a reply; the MCU holds heading with its IMU.
        if samples and np.linalg.norm(uv-samples[-1])>(12 if fine else 4):
            samples=[];angles=[];searches=[]
        samples.append(uv);angles.append(angle)
        if result.get('kind')=='search':searches.append(float(result['search_mm']))
        if len(samples)<2:continue
        u,v=np.median(samples[-2:],axis=0)
        if result.get('kind')=='search':
            packet=station_coarse_packet(dict(kind='search',search_axis=result.get('search_axis','x'),
                                             search_mm=float(np.median(searches[-2:]))),target)
        else:
            packet=(station_fine_packet(dict(u=u,v=v,line_angle_deg=float(np.median(angles[-2:])))) if fine else
                    station_coarse_packet(dict(u=u,v=v,line_angle_deg=float(np.median(angles[-2:]))),target))
        port.write(make_frame('P',packet));port.flush()
        return dict(result,u=float(u),v=float(v),line_angle_deg=angle,fine=fine)
    port.write(make_frame('P','000000004'));port.flush()
    return None
