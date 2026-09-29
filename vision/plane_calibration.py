"""Offline planar mapping for the printed board; never opens hardware.

Coordinates refer to board origin P01, not wheel edge or motor zero.
Use the same camera geometry and fixed target height as the measured points.
"""
import argparse
import csv
import json
from pathlib import Path
import cv2
import numpy as np


def project(h, uv):
    p=np.column_stack((uv,np.ones(len(uv)))).dot(h.T)
    if np.any(np.abs(p[:,2])<1e-9):
        raise ValueError('目标接近平面映射奇点，不能使用此坐标')
    return p[:,:2]/p[:,2,None]


def fit(rows):
    if len(set(r['id'] for r in rows))!=len(rows):
        raise ValueError('点号不能重复')
    train=[r for r in rows if r['role']=='train']
    check=[r for r in rows if r['role']=='check']
    if len(train)<6 or len(check)<3:
        raise ValueError('至少6个拟合点和3个独立验证点；建议填写全部15点')
    placements={(r.get('board_offset_x_mm',0),r.get('board_offset_y_mm',0)) for r in train}
    for placement in placements:
        if not any((r.get('board_offset_x_mm',0),r.get('board_offset_y_mm',0))==placement for r in check):
            raise ValueError('每个标定板位置都需要独立验证点，特别是画面边缘')
    def arrays(points):
        uv=np.array([[float(r['u']),float(r['v'])] for r in points],dtype=float)
        xy=np.array([[float(r['x_mm']),float(r['y_mm'])] for r in points],dtype=float)
        if not np.isfinite(uv).all() or not np.isfinite(xy).all():
            raise ValueError('坐标必须是有限数值')
        if np.any(uv<0) or np.any(uv>np.array([639,479])):
            raise ValueError('U/V必须来自640×480工作画面')
        return uv,xy
    uv,xy=arrays(train)
    if any(np.linalg.matrix_rank(p-p.mean(axis=0))<2 for p in (uv,xy)):
        raise ValueError('拟合点不能在同一条直线上')
    h,_=cv2.findHomography(uv,xy,method=0)
    if h is None or not np.isfinite(h).all() or np.linalg.matrix_rank(h)<3:
        raise ValueError('映射无效，请重新检查点位')
    # The fitted homography defines coordinates for every pixel, including
    # regions outside the measured convex hull. Reject a pole in the image.
    frame_corners=np.array([[0,0],[639,0],[639,479],[0,479]],dtype=float)
    denominators=np.column_stack((frame_corners,np.ones(4))).dot(h[2])
    if np.any(np.abs(denominators)<1e-9) or np.any(np.sign(denominators)!=np.sign(denominators[0])):
        raise ValueError('整幅画面内存在平面映射奇点，不能外推')
    metrics={}
    for name,points in [('train',train),('check',check)]:
        src,dst=arrays(points)
        errors=np.linalg.norm(project(h,src)-dst,axis=1)
        metrics[name]={'rms_mm':float(np.sqrt(np.mean(errors**2))),
                       'max_mm':float(errors.max()),
                       'points':[{'id':r['id'],'error_mm':float(e)} for r,e in zip(points,errors)]}
    hull=cv2.convexHull(np.array([[float(r['u']),float(r['v'])] for r in rows],dtype=np.float32)).reshape(-1,2)
    metrics['coverage_percent']=float(100*cv2.contourArea(hull)/(640*480))
    metrics['frame_corner_extrapolation_px']=[
        float(max(0,-cv2.pointPolygonTest(hull,tuple(corner),True)))
        for corner in frame_corners]
    # Exact sensor edges cannot be certified by a board whose point centres remain
    # inside the image. Track a practical 30 px inset separately from extrapolation.
    corner_targets=[('左上',30,30),('右上',609,30),('右下',609,449),('左下',30,449)]
    check_uv,_=arrays(check)
    metrics['frame_targets']=[
        {'name':name,'u':u,'v':v,
         'inside_sampled_hull':bool(cv2.pointPolygonTest(hull,(float(u),float(v)),False)>=0),
         'nearest_check_px':float(np.min(np.linalg.norm(check_uv-np.array([u,v]),axis=1)))}
        for name,u,v in corner_targets]
    metrics['inner_frame_ready']=bool(
        metrics['check']['max_mm']<=10 and
        all(target['inside_sampled_hull'] and target['nearest_check_px']<=140
            for target in metrics['frame_targets']))
    return {'coordinate_system':'board P01 origin; X right; Y toward board top',
            'image_size':[640,480],'fixed_plane_only':True,
            'full_frame_fit':True,
            'pixel_to_board_mm':h.tolist(),'metrics':metrics,
            'sampled_pixel_hull':hull.tolist()}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path)
    parser.add_argument('--output',type=Path,default=Path('plane_calibration.json'))
    parser.add_argument('--predict',type=float,nargs=2,metavar=('U','V'))
    parser.add_argument('--max-check-error',type=float,default=10,
                        help='验证最大误差阈值mm，默认10；超出时不输出配置')
    args=parser.parse_args()
    try:
        if not np.isfinite(args.max_check_error) or args.max_check_error<=0:
            raise ValueError('误差阈值必须为正数')
        with args.csv.open(encoding='utf-8-sig',newline='') as f:
            rows=list(csv.DictReader(f))
        if any(r.get('role') not in ('train','check') for r in rows):
            raise ValueError('role必须是train或check')
        result=fit(rows)
        for name in ('train','check'):
            m=result['metrics'][name]
            print('%s: RMS %.2f mm; max %.2f mm'%(name,m['rms_mm'],m['max_mm']))
        if result['metrics']['check']['max_mm']>args.max_check_error:
            raise ValueError('独立验证误差超限，不保存。检查点位、打印尺寸或镜头畸变；不要仅放宽阈值')
        if args.predict:
            p=np.array(args.predict)
            hull=np.array(result['sampled_pixel_hull'],dtype=np.float32)
            if not np.isfinite(p).all() or cv2.pointPolygonTest(hull,tuple(p),False)<0:
                raise ValueError('预测点在采样范围外，需扩大标定覆盖区域')
            xy=project(np.array(result['pixel_to_board_mm']),p.reshape(1,2))[0]
            print('板面坐标 X=%.2f mm, Y=%.2f mm；不是电机指令'%tuple(xy))
        args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print('已保存：'+str(args.output))
    except (ValueError,KeyError,TypeError,OSError,cv2.error) as exc:
        parser.exit(2,'标定失败：%s\n'%exc)


if __name__=='__main__': main()
