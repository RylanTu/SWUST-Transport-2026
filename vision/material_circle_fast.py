"""Colour-guided search and conservative subpixel circle refinement.

All coordinates refer to the caller's undistorted working image. Neither
search cropping nor refinement changes its origin or height mapping.
"""
import cv2
import numpy as np

_map_key = None
_maps = None


def material_color_mask(hsv, code, bands):
    """Allow bounded shading/desaturation without crossing saved hue bands.

    Peripheral shading and reflections reduce V/S. Only lower those bounds;
    do not expand hue or the black preset. The legacy yellow upper
    S/V caps are corrected; user-defined custom upper bounds are retained. This mask is
    shared by colour-guided search and top validation, with geometry and
    colour dominance still required before any coordinate is sent.
    Saved calibration samples and ring thresholds remain unchanged.
    """
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in bands:
        lower = np.array(low, dtype=np.uint8)
        if str(code) != '5':
            lower[1] = max(min(int(low[1]), 20), round(int(low[1]) * .6))
            lower[2] = max(min(int(low[2]), 25), round(int(low[2]) * .65))
        upper = np.array(high, dtype=np.uint8)
        if str(code) == '5':
            # Hue is undefined near grey/black; a saved hue floor must not
            # discard neutral pixels. Retain the user's S/V limits.
            lower[0], upper[0] = 0, 180
        # The legacy yellow preset clipped bright/saturated real yellow tops.
        # Correct that exact preset only; custom bands and hue remain intact.
        if str(code) == '2' and tuple(low) == (20, 90, 90) and tuple(high) == (30, 150, 175):
            upper[1:] = 255
        mask |= cv2.inRange(hsv, lower, upper)
    return mask


def material_edge_candidates(frame, hsv, threshold, expected_radius=None):
    """Search intensity and HSV value without changing colour or coordinates.

    Blue carries little grayscale weight. Its cap/body boundary is visible
    in V even when grayscale misses it. Every seed still passes the same
    colour, radius, full perimeter and top-face checks in the caller.
    """
    gray=cv2.GaussianBlur(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY),(9,9),2)
    value=cv2.GaussianBlur(hsv[:,:,2],(9,9),2)
    # Fast proposals use the same radius interval as final validation. The
    # caller retains the old broad search as a fallback for weaker outlines.
    minimum,maximum=18,65
    if expected_radius:
        minimum=max(18,int(np.ceil(expected_radius*.8)))
        maximum=min(65,int(np.floor(expected_radius*1.2)))
    seeds=[]
    distances=[]
    for source,channel in enumerate((gray,value)):
        found=cv2.HoughCircles(channel,cv2.HOUGH_GRADIENT,1,8,
                              param1=25,param2=threshold,minRadius=minimum,maxRadius=maximum)
        if found is not None:seeds.extend((u,v,r,source) for u,v,r in found[0])
        distances.append(cv2.distanceTransform(255-cv2.Canny(channel,5,15),cv2.DIST_L2,3))
    circles=np.asarray([seeds],dtype=np.float32) if seeds else None
    return gray,circles,distances


def occluded_top_circles(frame, hsv, masks, expected_radius, existing, allow_black,
                         target_color=None):
    """Recover missing colours from a measured arc, never a colour centroid.

    A hidden cap can bias the visible colour centroid towards its exposed side.
    Fit only edges with cap colour on the inside and a brightness boundary.
    Distributed arc samples and a bounded radius are required;
    black needs 150 degrees because its colour alone is less distinctive.
    Completely hidden caps have no measurement and produce no coordinate.
    """
    if not expected_radius:
        return []
    missing=set(masks)-{row['color'] for row in existing}
    if target_color is not None:
        allowed={str(c) for c in target_color} if isinstance(target_color,(tuple,list,set)) else {str(target_color)}
        missing.intersection_update(allowed)
    if not allow_black:
        missing.discard('5')
    if not missing:
        return []
    value=cv2.GaussianBlur(hsv[:,:,2],(5,5),1)
    seeds=cv2.HoughCircles(value,cv2.HOUGH_GRADIENT,1,8,param1=25,
                          param2=12,minRadius=round(expected_radius*.8),
                          maxRadius=round(expected_radius*1.2))
    if seeds is None:
        return []
    edges=cv2.Canny(value,15,40)
    height,width=value.shape
    edge_y,edge_x=np.nonzero(edges)
    output=[]
    for u,v,r in seeds[0]:
        if u-r<0 or v-r<0 or u+r>=width or v+r>=height:
            continue
        left,top=max(0,int(u-r)),max(0,int(v-r))
        right,bottom=min(width,int(u+r)+2),min(height,int(v+r)+2)
        yy,xx=np.ogrid[top:bottom,left:right]
        face=(xx-u)**2+(yy-v)**2<(.8*r)**2
        scores={code:float(np.mean(mask[top:bottom,left:right][face]>0))
                for code,mask in masks.items()}
        chromatic={code:score for code,score in scores.items() if code!='5'}
        code=max(chromatic,key=chromatic.get)
        if scores[code]<.35 and allow_black:
            code='5'
        if code not in missing or scores[code]<.4:
            continue
        if code!='5' and scores[code]/max(sum(chromatic.values()),1e-6)<.8:
            continue
        if code=='5' and scores[code]>.85:
            continue
        if code=='5':
            exposed=hsv[top:bottom,left:right][face]
            occluder=exposed[exposed[:,2]>65]
            # A black cap behind the light claw has a distinct bright
            # occluder. Slightly brighter floor/body shading is not one.
            if (len(occluder)<40 or np.median(occluder[:,2])<100 or
                    np.median(occluder[:,1])>65):
                continue
        # Restrict the fit to the seed neighbourhood; a distant side wall
        # must not move the centre onto another circle.
        x,y=edge_x,edge_y
        distance=np.hypot(x-u,y-v)
        chosen=np.abs(distance-r)<3.5
        x,y=x[chosen],y[chosen]
        angle=np.arctan2(y-v,x-u)
        ix=np.clip(np.round(u+.75*r*np.cos(angle)).astype(int),0,width-1)
        iy=np.clip(np.round(v+.75*r*np.sin(angle)).astype(int),0,height-1)
        ox=np.clip(np.round(u+1.1*r*np.cos(angle)).astype(int),0,width-1)
        oy=np.clip(np.round(v+1.1*r*np.sin(angle)).astype(int),0,height-1)
        contrast=value[iy,ix].astype(float)-value[oy,ox]
        visible=(masks[code][iy,ix]>0)&(np.abs(contrast)>8)
        if code!='5':
            visible &= contrast>8
        else:
            visible &= contrast<-8
            pixels=hsv[top:bottom,left:right][face & (masks[code][top:bottom,left:right]>0)]
            if (np.median(pixels[:,1])>40 or
                    np.percentile(pixels[:,2],80)-np.percentile(pixels[:,2],10)>20):
                continue
        x,y=x[visible].astype(float),y[visible].astype(float)
        if len(x)<32:
            continue
        for _ in range(3):
            local_x,local_y=x-u,y-v
            fit=np.linalg.lstsq(np.column_stack((2*local_x,2*local_y,np.ones(len(x)))),
                                local_x**2+local_y**2,rcond=1e-12)[0]
            squared=fit[2]+fit[0]**2+fit[1]**2
            if squared<=0:
                break
            fu,fv,fr=u+fit[0],v+fit[1],np.sqrt(squared)
            residual=np.abs(np.hypot(x-fu,y-fv)-fr)
            keep=residual<1.5
            if np.count_nonzero(keep)<32:
                break
            x,y=x[keep],y[keep]
        else:
            sectors=np.floor((np.arctan2(y-fv,x-fu)+np.pi)*24/(2*np.pi)).astype(int)%24
            support=len(np.unique(sectors))/24.
            error=np.sqrt(np.mean((np.hypot(x-fu,y-fv)-fr)**2))
            if (support<(10 if code=='5' else 6)/24. or error>1 or np.hypot(fu-u,fv-v)>6 or
                    abs(fr-expected_radius)>expected_radius*.2 or abs(fr-r)>4):
                continue
            if support<7/24. and (error>.65 or np.hypot(fu-u,fv-v)>2 or abs(fr-r)>2):
                continue
            # Interleaved edge subsets must independently reproduce the centre.
            # Short/ambiguous arcs can otherwise have a small residual but
            # an unstable centre far beyond their visible segment.
            stable=True
            for offset in (0,1):
                sx,sy=x[offset::2]-u,y[offset::2]-v
                check=np.linalg.lstsq(np.column_stack((2*sx,2*sy,np.ones(len(sx)))),
                                      sx*sx+sy*sy,rcond=1e-12)[0]
                if np.hypot(u+check[0]-fu,v+check[1]-fv)>1.5:
                    stable=False
            if not stable:
                continue
            # A neutral dark patch alone is insufficient for black: require
            # dark, low-saturation exposed face rather than ground lettering.
            if code=='5' and (np.median(hsv[iy[visible],ix[visible],1])>65 or
                             np.median(hsv[iy[visible],ix[visible],2])>65):
                continue
            output.append(dict(u=float(fu),v=float(fv),r=float(fr),color=code,
                               coverage=scores[code],support=support,
                               quality=float(support-2*abs(fr-expected_radius)/expected_radius),
                               black_geometry=code=='5',partial=True,
                               arc_fit_error=float(error)))
    selected=[]
    for row in sorted(output,key=lambda item:item['quality'],reverse=True):
        if not any(row['color']==other['color'] and
                   np.hypot(row['u']-other['u'],row['v']-other['v'])<expected_radius
                   for other in selected):
            selected.append(row)
    return selected


def undistort_maps(matrix, distortion):
    global _map_key, _maps
    key = (matrix.shape, matrix.tobytes(), distortion.shape, distortion.tobytes())
    if key != _map_key:
        _maps = cv2.initUndistortRectifyMap(
            matrix, distortion, None, matrix, (640, 480), cv2.CV_16SC2)
        _map_key = key
    return _maps


def refine_centers(frame, rows):
    """Fit a full, nearby edge circle; retain Hough on ambiguous/partial edges."""
    output = []
    height, width = frame.shape[:2]
    for original in rows:
        row = dict(original)
        u, v, radius = (float(row[name]) for name in ('u', 'v', 'r'))
        margin = int(np.ceil(radius + 7))
        left, top = max(0, int(u)-margin), max(0, int(v)-margin)
        right, bottom = min(width, int(u)+margin+1), min(height, int(v)+margin+1)
        gray = cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 1)
        ys, xs = np.nonzero(cv2.Canny(gray, 15, 40))
        x, y = xs.astype(float)+left-u, ys.astype(float)+top-v
        chosen = np.abs(np.hypot(x, y)-radius) < 3.5
        x, y = x[chosen], y[chosen]
        if len(x) < 40:
            output.append(row)
            continue
        # Twelve occupied angular sectors avoid fitting a short side-wall arc.
        sectors = np.floor((np.arctan2(y, x)+np.pi)*16/(2*np.pi)).astype(int)%16
        if len(np.unique(sectors)) < 12:
            output.append(row)
            continue
        fit = None
        for _ in range(2):
            fit = np.linalg.lstsq(np.column_stack((2*x, 2*y, np.ones(len(x)))),
                                  x*x+y*y, rcond=1e-12)[0]
            squared = fit[2]+fit[0]**2+fit[1]**2
            if squared <= 0:
                fit = None
                break
            fitted_radius = np.sqrt(squared)
            residual = np.abs(np.hypot(x-fit[0], y-fit[1])-fitted_radius)
            keep = residual < 1.5
            if np.count_nonzero(keep) < 40:
                fit = None
                break
            x, y = x[keep], y[keep]
        if fit is not None:
            sectors = np.floor((np.arctan2(y-fit[1], x-fit[0])+np.pi)*16/(2*np.pi)).astype(int)%16
            if (len(np.unique(sectors)) >= 12 and
                    np.hypot(fit[0], fit[1]) <= 2 and
                    abs(fitted_radius-radius) <= 2.5 and
                    np.sqrt(np.mean((np.hypot(x-fit[0], y-fit[1])-fitted_radius)**2)) <= 1):
                # Keep the validated Hough radius; refine only the centre.
                row['u'], row['v'] = u+float(fit[0]), v+float(fit[1])
                row['refined'] = True
        output.append(row)
    return output


def target_circles(frame, color, detector, mask_fn, expected_radius=None,
                   previous=None, force_full=False):
    """Search colour components first; periodically retry the original full view.

    ``detector`` still checks colour dominance, perimeter support and top-face
    geometry. A crop result is translated back before any confirmation/map.
    """
    height, width = frame.shape[:2]
    boxes = []
    if force_full:
        boxes = [(0, 0, width, height)]
    elif previous is not None:
        u, v = previous
        boxes = [(max(0, int(u)-100), max(0, int(v)-100),
                  min(width, int(u)+101), min(height, int(v)+101))]
    else:
        mask = mask_fn(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), color, 'material')
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:8]:
            if cv2.contourArea(contour) < 80:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            box = (max(0, x-70), max(0, y-70), min(width, x+w+70), min(height, y+h+70))
            # Merge overlapping padded regions to avoid duplicate Hough work.
            index = 0
            while index < len(boxes):
                other = boxes[index]
                if box[0] < other[2] and other[0] < box[2] and box[1] < other[3] and other[1] < box[3]:
                    box = (min(box[0], other[0]), min(box[1], other[1]),
                           max(box[2], other[2]), max(box[3], other[3]))
                    boxes.pop(index)
                    index = 0
                else:
                    index += 1
            boxes.append(box)
    rows = []
    for left, top, right, bottom in boxes:
        for result in detector(frame[top:bottom, left:right], expected_radius,
                               allow_black=str(color)=='5', hough_param2=15,
                               target_color=str(color)):
            if str(result['color']) == str(color):
                row = dict(result)
                row['u'], row['v'] = row['u']+left, row['v']+top
                rows.append(row)
    return rows


def recover_black_top(frame, hsv, expected_radius, circles, edge_channels):
    # Preserve the established centre when ordinary channel recovery works.
    rows=_recover_black_channels(frame,hsv,expected_radius,circles,edge_channels,False)
    if rows:
        return rows
    return _recover_black_channels(frame,hsv,expected_radius,circles,edge_channels,True)


def _recover_black_channels(frame, hsv, expected_radius, circles, edge_channels, enhance):
    """Recover a faint cap only inside a verified larger black body.

    Blue and green channels must independently locate the same full circle.
    This runs only after normal black detection fails; a shadow alone supplies
    neither the verified enclosing body nor two agreeing cap measurements.
    """
    if not expected_radius:
        return []
    theta=np.arange(72)*2*np.pi/72
    bodies=[]
    output=[]
    for bu,bv,br,source in circles:
        if not 1.2*expected_radius<=br<=1.6*expected_radius:
            continue
        xs=np.round(bu+br*np.cos(theta)).astype(int)
        ys=np.round(bv+br*np.sin(theta)).astype(int)
        if np.any((xs<0)|(xs>=hsv.shape[1])|(ys<0)|(ys>=hsv.shape[0])):
            continue
        support=float(np.mean(edge_channels[int(source)][ys,xs]<2.5))
        if support<.9 or not black_top_is_valid(hsv,float(bu),float(bv),float(br),support):
            continue
        if any(np.hypot(bu-u,bv-v)<5 for u,v in bodies):
            continue
        bodies.append((bu,bv))
        left,top=max(0,int(bu-br)-3),max(0,int(bv-br)-3)
        right,bottom=min(frame.shape[1],int(bu+br)+4),min(frame.shape[0],int(bv+br)+4)
        measured=[]
        for channel in (0,1):
            plane=cv2.GaussianBlur(frame[top:bottom,left:right,channel],(5,5),1)
            # Boost weak local gradients only; colour/brightness checks below
            # still use the original image. A flat channel remains flat.
            if enhance:
                plane=np.clip((plane.astype(np.float32)-float(np.median(plane)))*2+100,0,255).astype(np.uint8)
            seeds=cv2.HoughCircles(plane,cv2.HOUGH_GRADIENT,1,1 if enhance else 8,
                                  param1=12,param2=10 if enhance else 15,
                                  minRadius=int(np.ceil(expected_radius*.9)),
                                  maxRadius=int(np.floor(expected_radius*1.1)))
            edges=cv2.distanceTransform(255-cv2.Canny(plane,5,15),cv2.DIST_L2,3)
            candidates=[]
            for u,v,r in ([] if seeds is None else seeds[0]):
                if np.hypot(u+left-bu,v+top-bv)>br-r+2:
                    continue
                xs=np.round(u+r*np.cos(theta)).astype(int)
                ys=np.round(v+r*np.sin(theta)).astype(int)
                if np.any((xs<0)|(xs>=plane.shape[1])|(ys<0)|(ys>=plane.shape[0])):
                    continue
                edge_support=float(np.mean(edges[ys,xs]<2.5))
                if edge_support>=.85:
                    candidates.append((float(u+left),float(v+top),float(r),edge_support))
            measured.append(candidates)
        for u,v,r,support in measured[0]:
            for gu,gv,gr,gs in measured[1]:
                if np.hypot(u-gu,v-gv)>2.5 or abs(r-gr)>2:
                    continue
                cu,cv=(u+gu)/2,(v+gv)/2
                radius=(r+gr)/2
                yy,xx=np.ogrid[top:bottom,left:right]
                face=(xx-cu)**2+(yy-cv)**2<(.72*radius)**2
                pixels=hsv[top:bottom,left:right][face]
                if (len(pixels)<40 or not 25<=np.median(pixels[:,2])<=65 or
                        np.median(pixels[:,1])>60 or
                        np.percentile(pixels[:,2],80)-np.percentile(pixels[:,2],10)>12 or
                        np.mean(pixels[:,2]<=65)<.95 or
                        np.percentile(pixels[:,1],90)>110):
                    continue
                quality=min(support,gs)-2*abs(radius-expected_radius)/expected_radius
                output.append(dict(u=cu,v=cv,r=radius,color='5',coverage=.9,
                                   support=min(support,gs),quality=quality,
                                   black_geometry=True,black_channel_recovery=True))
    return sorted(output,key=lambda row:row['quality'],reverse=True)[:1]


def black_weak_top_is_valid(hsv, u, v, radius, support, circles, edge_channels):
    """Recover a dim top only when a larger, validated dark body surrounds it.

    Reuse Hough seeds from this image. The body is supporting evidence only;
    its centre is never returned as the grasp coordinate.
    """
    if support < .72:
        return False
    span=int(np.ceil(.72*radius))+1
    left,top=max(0,int(u)-span),max(0,int(v)-span)
    right,bottom=min(hsv.shape[1],int(u)+span+1),min(hsv.shape[0],int(v)+span+1)
    yy,xx=np.ogrid[top:bottom,left:right]
    pixels=hsv[top:bottom,left:right][(xx-u)**2+(yy-v)**2 < (.72*radius)**2]
    if (len(pixels)<40 or not 25<=np.median(pixels[:,2])<=65 or
            np.median(pixels[:,1])>60 or
            np.percentile(pixels[:,2],80)-np.percentile(pixels[:,2],10)>12 or
            np.mean((pixels[:,1]<=80)&(pixels[:,2]<=65))<.85):
        return False
    theta=np.arange(72)*2*np.pi/72
    levels=[]
    for scale in (.72,1.16):
        x=u+radius*scale*np.cos(theta);y=v+radius*scale*np.sin(theta)
        if np.any((x<0)|(x>=hsv.shape[1]-1)|(y<0)|(y>=hsv.shape[0]-1)):
            return False
        levels.append(cv2.remap(hsv[:,:,2],x[None,:].astype(np.float32),
            y[None,:].astype(np.float32),cv2.INTER_LINEAR).ravel().astype(float))
    contrast=levels[0]-levels[1]
    # Darker exposure scales the boundary contrast too. Keep a floor and
    # require the same angular coverage and verified enclosing body.
    contrast_min=float(np.clip(np.median(pixels[:,2])*.15,6,8))
    if (np.mean(contrast>=contrast_min)<.30 or np.mean(contrast<=-contrast_min)<.30 or
            np.mean(np.abs(contrast)>=contrast_min)<.78):
        return False
    for bu,bv,br,source in circles:
        if not 1.2*radius<=br<=1.6*radius:
            continue
        if np.hypot(bu-u,bv-v)>br-radius+.15*radius:
            continue
        xs=np.round(bu+br*np.cos(theta)).astype(int)
        ys=np.round(bv+br*np.sin(theta)).astype(int)
        if np.any((xs<0)|(xs>=hsv.shape[1])|(ys<0)|(ys>=hsv.shape[0])):
            continue
        body_support=float(np.mean(edge_channels[int(source)][ys,xs]<2.5))
        if body_support>=.9 and black_top_is_valid(hsv,float(bu),float(bv),float(br),body_support):
            return True
    return False


def black_top_is_valid(hsv, u, v, radius, support):
    """A neutral, uniform disc with a circular brightness boundary.

    Reflected black tops may be brighter than the black HSV band. Both a
    dark disc on bright floor and a grey top surrounded by its dark body
    are supported; printed text and ground-ring interiors fail the boundary.
    """
    if support < .72:
        return False
    span=int(np.ceil(radius*1.6))
    left,top=max(0,int(u)-span),max(0,int(v)-span)
    right,bottom=min(hsv.shape[1],int(u)+span+1),min(hsv.shape[0],int(v)+span+1)
    patch=hsv[top:bottom,left:right]
    yy,xx=np.ogrid[top:bottom,left:right]
    face=(xx-u)**2+(yy-v)**2 < (.72*radius)**2
    pixels=patch[face]
    if len(pixels)<40 or np.mean((pixels[:,2]<=65)|((pixels[:,1]<=80)&(pixels[:,2]<=130)))<.85:
        return False
    spread=float(np.percentile(pixels[:,2],80)-np.percentile(pixels[:,2],10))
    theta=np.arange(72)*2*np.pi/72
    levels=[]
    for scale in (.72,1.16):
        x=u+radius*scale*np.cos(theta);y=v+radius*scale*np.sin(theta)
        if np.any((x<0)|(x>=hsv.shape[1]-1)|(y<0)|(y>=hsv.shape[0]-1)):
            return False
        levels.append(cv2.remap(hsv[:,:,2],x[None,:].astype(np.float32),
            y[None,:].astype(np.float32),cv2.INTER_LINEAR).ravel().astype(float))
    contrast=levels[0]-levels[1]
    # A reflected grey cap must retain a dark body rim. A grey floor
    # patch enclosed by bright paint (hexagons/digits) is not a black block.
    # A textured reflected cap may have mixed bright/dark edge polarity.
    # Only this high-support, neutral, bounded-reflection case uses |contrast|.
    if spread>20:
        brightness=float(np.median(pixels[:,2]))
        # Venue lights can raise a textured black cap above V=70. Keep the
        # neutral face and strong circular edge; brighter caps must also
        # expose a darker body rim, rather than a grey patch in bright paint.
        return (spread<=50 and support>=.85 and
                25<=brightness<=110 and
                np.median(pixels[:,1])<=40 and
                (brightness<=70 or np.mean(contrast>=8)>=.45) and
                np.mean(np.abs(contrast)>=8)>=.78)
    # A uniform dark cap can face bright floor on one side and its darker
    # cylinder body on the other. Require strong full-circle support, a
    # neutral face and both edge polarities, rather than treating it as a
    # single shadow boundary. Leave brighter/textured-cap checks unchanged.
    if (support >= .85 and 25 <= np.median(pixels[:,2]) <= 65
            and np.median(pixels[:,1]) <= 60 and spread <= 12
            and np.mean(contrast >= 8) >= .45
            and np.mean(contrast <= -8) >= .15
            and np.mean(np.abs(contrast) >= 8) >= .72):
        return True
    if np.median(pixels[:,2]) > 65:
        return np.mean(contrast>=8)>=.72
    return np.mean(contrast<=-8)>=.72
