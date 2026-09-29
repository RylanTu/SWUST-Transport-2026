"""Confirmed top-circle observations and conservative per-colour centre correction."""
import math
import statistics
import numpy as np
import cv2


def match_center(candidates, u, v, color, radius_px=35):
    """Match a manual top centre to a detection from the *same frozen frame*."""
    nearby=sorted(((math.hypot(row['u']-u,row['v']-v),row) for row in candidates),
                  key=lambda item:item[0])
    nearby=[(distance,row) for distance,row in nearby if distance<=radius_px]
    same=[(distance,row) for distance,row in nearby if str(row['color'])==str(color)]
    if same:
        distance,row=same[0]
        return dict(status='matched',auto_u=float(row['u']),auto_v=float(row['v']),
                    error_px=round(distance,2))
    return dict(status='wrong_color' if nearby else 'missed',auto_u=None,auto_v=None,
                error_px=None)


def center_bias(config, color, u, v):
    """Use only nearby confirmed hits; sparse, inconsistent or large bias stays off."""
    rows=[row for row in config.get('material_center_samples',[])
          if row.get('status')=='matched' and str(row.get('color'))==str(color)
          and all(isinstance(row.get(key),(int,float)) and math.isfinite(row[key])
                  for key in ('auto_u','auto_v','manual_u','manual_v'))]
    nearby=sorted(((math.hypot(row['auto_u']-u,row['auto_v']-v),row) for row in rows),
                  key=lambda item:item[0])
    if not nearby or nearby[0][0]>80:return 0.0,0.0
    nearby=[row for distance,row in nearby if distance<=160][:7]
    if len(nearby)<3:return 0.0,0.0
    offsets=[(row['manual_u']-row['auto_u'],row['manual_v']-row['auto_v']) for row in nearby]
    du=float(statistics.median(item[0] for item in offsets))
    dv=float(statistics.median(item[1] for item in offsets))
    scatter=max(float(statistics.median(abs(item[index]-value) for item in offsets))
                for index,value in enumerate((du,dv)))
    if max(abs(du),abs(dv))>8 or scatter>3:return 0.0,0.0
    return du,dv


def select_top_candidate(rows, config):
    """Choose the top cap when Hough also finds the cylinder's ground rim.

    A point at positive height projects farther from the camera's ground
    projection than the corresponding point at ground height.  Only compare
    nearby, similarly sized circles of one colour so another object cannot
    displace the best-supported detection.
    """
    seed=max(rows,key=lambda row:row['quality'])
    required=('ground_h','camera_x_mm','camera_y_mm')
    if any(key not in config for key in required):
        return seed
    h=np.asarray(config['ground_h'],dtype=float)
    try:
        projected=np.linalg.inv(h) @ [config['camera_x_mm'],config['camera_y_mm'],1]
    except np.linalg.LinAlgError:
        return seed
    if not np.isfinite(projected).all() or abs(projected[2])<1e-9:
        return seed
    camera_u,camera_v=projected[:2]/projected[2]
    nearby=[row for row in rows if
            row['r']>=seed['r']*.7 and row['quality']>=seed['quality']*.65 and
            math.hypot(row['u']-seed['u'],row['v']-seed['v'])<=seed['r']*1.3]
    # The true elevated cap projects farther from the camera than its ground
    # rim, but a small spurious Hough circle can project even farther. Balance
    # that displacement with perimeter support rather than distance alone.
    return max(nearby,key=lambda row:
               (math.hypot(row['u']-camera_u,row['v']-camera_v)+
                4*seed['r']*row['quality'],row['quality']))


def candidate_region_is_full(frame, row, color, mask_for_color):
    """Refuse a rim when its same-colour cylinder runs out of the frame."""
    u,v=round(row['u']),round(row['v'])
    if not (0<=u<frame.shape[1] and 0<=v<frame.shape[0]):
        return False
    hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
    mask=mask_for_color(hsv,str(color),'material')
    _,labels,stats,_=cv2.connectedComponentsWithStats(mask)
    component=labels[v,u]
    if not component:
        return True  # Bright specular centres need not be inside the HSV band.
    x,y,w,h,area=stats[component]
    if area<math.pi*(row['r']*.5)**2:
        return True
    if x>0 and y>0 and x+w<frame.shape[1] and y+h<frame.shape[0]:
        return True
    # A broad HSV band can connect a complete top to the coloured background.
    # Accept that case only well inside the frame; a genuinely clipped top
    # remains unsafe even when its Hough circle happens to fit in the image.
    clearance=min(u,v,frame.shape[1]-1-u,frame.shape[0]-1-v)
    if area<=8*math.pi*row['r']**2 or clearance<=2.5*row['r']:
        return False
    radius=float(row['r'])
    span=math.ceil(1.4*radius)
    patch=hsv[max(0,v-span):min(frame.shape[0],v+span+1),
              max(0,u-span):min(frame.shape[1],u+span+1),1]
    yy,xx=np.ogrid[max(0,v-span):min(frame.shape[0],v+span+1),
                   max(0,u-span):min(frame.shape[1],u+span+1)]
    distance2=(xx-u)**2+(yy-v)**2
    face=distance2<(.7*radius)**2
    surround=(distance2>(1.05*radius)**2)&(distance2<(1.4*radius)**2)
    return float(np.median(patch[face]))-float(np.median(patch[surround]))>=10
