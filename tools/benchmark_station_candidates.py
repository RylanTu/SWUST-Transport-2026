"""离线比较三圆候选方案，精拟合与接受规则共用生产实现，不打开摄像头。"""
import argparse
import inspect
import json
import statistics
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'vision'))
import station_ring as ring


def contour_candidates(gray, method):
    """阈值只提供种子；是否为地面外环仍由原算法验证。"""
    paired = method.endswith('_paired')
    if paired:
        method = method[:-len('_paired')]
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    if method == 'fixed':
        _, mask = cv2.threshold(gray, 85, 255, cv2.THRESH_BINARY_INV)
    elif method == 'otsu':
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    elif method == 'adaptive':
        mask = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                     cv2.THRESH_BINARY_INV, 41, 9)
    elif method == 'normalized':
        gray = ring._normalize_ring_lighting(gray, 60)
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    elif method == 'canny':
        mask = cv2.Canny(gray, 35, 90)
    else:
        raise ValueError(method)
    rows = []
    for contour in cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2]:
        if len(contour) < 40 or cv2.contourArea(contour) < 700:
            continue
        (x, y), (w, h), angle = cv2.fitEllipse(contour)
        if min(w, h) <= 0 or min(w, h) / max(w, h) < .65:
            continue
        radius = float(np.sqrt(w*h)/2)
        if not 28 <= radius <= 85:
            continue
        points = contour[:, 0, :].astype(float) - (x, y)
        theta = np.deg2rad(angle)
        u = (points[:, 0]*np.cos(theta) + points[:, 1]*np.sin(theta)) / (w/2)
        v = (-points[:, 0]*np.sin(theta) + points[:, 1]*np.cos(theta)) / (h/2)
        if float(np.sqrt(np.mean((np.hypot(u, v)-1)**2))*radius) > 3:
            continue
        rows.append((float(x), float(y), radius))
    selected = []
    for row in sorted(rows, key=lambda r: -r[2]):
        if not any(np.hypot(row[0]-p[0], row[1]-p[1]) < 20 for p in selected):
            selected.append(row)
    if paired and len(selected) == 2:
        a,b=sorted(selected,key=lambda row:row[0])
        spacing=float(np.hypot(b[0]-a[0],b[1]-a[1]))
        radius=(a[2]+b[2])/2
        if 300 <= spacing <= 500 and abs(b[1]-a[1]) <= 60:
            # 仅提供中间圆搜索种子，仍必须在本帧验证真实同心印刷边缘。
            selected.append(((a[0]+b[0])/2,(a[1]+b[1])/2,radius))
        elif 120 <= spacing <= 280 and abs(b[1]-a[1]) <= 60:
            for anchor,other in ((a,b),(b,a)):
                x,y=2*anchor[0]-other[0],2*anchor[1]-other[1]
                if -radius*.65 <= x <= gray.shape[1]+radius*.65 and (x-radius<0 or x+radius>=gray.shape[1]):
                    selected.append((x,y,radius))
    return selected[:16]


def make_detector(method):
    if method == 'baseline':
        return lambda frame: ring.find_station_center(frame,fast_search=False)
    # 仅替换候选搜索与其预处理，其他生产精拟合和三圆判断逐字保留。
    source = inspect.getsource(ring.find_station_center).replace('fast_search=True):','fast_search=False):')
    source = source.replace('    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)\n', '')
    source = source.replace('    gray = cv2.GaussianBlur(gray, (9, 9), 2)\n', '')
    start = source.index('    def detect(image, offset=(0, 0)):')
    end = source.index('    circles = list(seed_rows)', start)
    source = source[:start] + '''    def detect(image, offset=(0, 0)):
        return [(x+offset[0], y+offset[1], r)
                for x, y, r in contour_candidates(image, method)]
''' + source[end:]
    scope = dict(vars(ring), contour_candidates=contour_candidates, method=method)
    exec(compile(source, '<station-candidate-'+method+'>', 'exec'), scope)
    return scope['find_station_center']


def make_cases():
    cases = []
    for name, expected in (('station_middle_lighting_a.jpg', (338,184)),
                           ('station_middle_lighting_b.jpg', (338,184)),
                           ('station_two_rings_left_edge.jpg', (181,135))):
        image = cv2.imread(str(ROOT/'vision/testdata'/name))
        cases.append((name, image, 'center', expected))
    image = cv2.imread(str(ROOT/'vision/testdata/station_two_rings_left_edge.jpg'))
    cases.append(('left_edge_mirrored', cv2.flip(image,1), 'center', (458,135)))
    short = cv2.imread(str(ROOT/'vision/testdata/station_short_right_arc.jpg'))
    cases.append(('short_right_arc', short, 'search_or_center', None))
    missing = image.copy(); missing[:,:450] = missing[:,600:601]
    cases.append(('erased_third_arc', missing, 'no_center', None))
    for scenario in ('digits','shadow','occluded','blank','shadow_discs','single_disc'):
        image = np.full((480,640,3),180,np.uint8)
        if scenario not in ('blank','shadow_discs','single_disc'):
            for index,x in enumerate((113,320,523)):
                for r in (35,48,60): cv2.circle(image,(x,140),r,(65,65,65),3)
                cv2.putText(image,str(index+1),(x-12,155),0,1,(40,40,40),3)
                if scenario == 'occluded': cv2.circle(image,(x+8,148),39,(160,60,60),-1)
            if scenario == 'shadow': image[:,250:360]=(image[:,250:360].astype(float)*.55).astype(np.uint8)
            expected = (320,140); kind = 'center'
        else:
            expected = None; kind = 'no_center'
            if scenario == 'shadow_discs':
                for x in (113,320,523):
                    for r,v in ((60,130),(48,100),(35,70)):cv2.circle(image,(x,140),r,(v,v,v),-1)
            if scenario == 'single_disc': cv2.circle(image,(320,140),60,(40,40,40),-1)
        cases.append((scenario,image,kind,expected))
    return cases


def correct(result, kind, expected):
    center = result is not None and result.get('kind','center') == 'center'
    if kind == 'no_center': return not center
    if kind == 'search_or_center': return result is not None
    return center and len(result.get('circles',[])) == 3 and np.hypot(result['u']-expected[0],result['v']-expected[1]) <= 7


def run(repeats):
    cv2.setNumThreads(1)
    detectors = {mode:make_detector(mode) for mode in
                 ('baseline','fixed','otsu','adaptive','normalized','canny',
                  'adaptive_paired','canny_paired')}
    methods = dict(detectors)
    methods['production_fast']=ring.find_station_center
    for name in ('otsu','adaptive','normalized','canny','adaptive_paired','canny_paired'):
        def hybrid(frame, detector=detectors[name]):
            result=detector(frame)
            if result is not None and result.get('kind','center')=='center':return result
            return ring.find_station_center(frame,fast_search=False)
        methods[name+'_fallback'] = hybrid
    records = []
    for case,frame,kind,expected in make_cases():
        for method,detector in methods.items():
            detector(frame)  # 每个方案同样预热一次。
            durations=[];outputs=[]
            for _ in range(repeats):
                start=time.perf_counter();result=detector(frame)
                durations.append((time.perf_counter()-start)*1000)
                outputs.append(correct(result,kind,expected))
            error=None
            if expected and result and result.get('kind','center')=='center':
                error=float(np.hypot(result['u']-expected[0],result['v']-expected[1]))
            records.append(dict(case=case,method=method,ok=all(outputs),
                                median_ms=statistics.median(durations),max_ms=max(durations),
                                error_px=error,result=result))
    summary=[]
    for method in methods:
        selected=[r for r in records if r['method']==method]
        summary.append(dict(method=method,passed=sum(r['ok'] for r in selected),
                            cases=len(selected),mean_median_ms=statistics.mean(r['median_ms'] for r in selected),
                            worst_case_ms=max(r['median_ms'] for r in selected),
                            failures=[r['case'] for r in selected if not r['ok']]))
    return dict(opencv=cv2.__version__,threads=cv2.getNumThreads(),repeats=repeats,
                note='本机离线测试；合成样本和已有人工确认的场地图，不代表Jetson实测或整体比赛成功率。',
                summary=summary,records=records)


def joint_benchmark(repeats):
    """完整精定位及原生反光裁剪图补测，保存是否检出和实际坐标。"""
    from unittest.mock import patch
    original=ring.find_station_center
    def legacy(*args,**kwargs):
        kwargs['fast_search']=False
        return original(*args,**kwargs)
    rows=[]
    for name in ('station_middle_lighting_a.jpg','station_middle_lighting_b.jpg'):
        image=cv2.imread(str(ROOT/'vision/testdata'/name))
        crop=ring.fine_station_crop(image)
        for method,detector in (('baseline',legacy),('production_fast',original)):
            with patch.object(ring,'find_station_center',detector):
                ring.station_joint_center(image,crop)
                durations=[];outputs=[]
                for _ in range(repeats):
                    start=time.perf_counter();result=ring.station_joint_center(image,crop)
                    durations.append((time.perf_counter()-start)*1000);outputs.append(result)
                rows.append(dict(case=name,method=method,median_ms=statistics.median(durations),
                                 all_found=all(x is not None for x in outputs),result=result))
    for name,seed in (('station_glare_native_crop.jpg',(400,408,290)),
                      ('station_laminate_native_crop.jpg',(397.84,388.7,299.955))):
        image=cv2.imread(str(ROOT/'vision/testdata'/name));durations=[]
        ring.refine_ring_center(image,seed)
        for _ in range(repeats):
            start=time.perf_counter();point,accepted=ring.refine_ring_center(image,seed)
            durations.append((time.perf_counter()-start)*1000)
        rows.append(dict(case=name,method='shared_native_refinement',
                         median_ms=statistics.median(durations),accepted=bool(accepted),point=point))
    return rows


if __name__ == '__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--repeats',type=int,default=5)
    parser.add_argument('--output',default=str(ROOT/'tmp/station-candidate-benchmark.json'))
    args=parser.parse_args();result=run(args.repeats)
    result['joint_refinement']=joint_benchmark(args.repeats)
    Path(args.output).write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result['summary'],ensure_ascii=False,indent=2))
