"""World-coordinate navigation configuration, shared by web and STM32 export."""
import copy
import json
import math
from pathlib import Path
import threading

NAMES=['左上道路点','原料区道路点','起点1入口','暂存区道路点','中心道路点','扫码区道路点','左下道路点','粗加工区道路点','起点2入口']
EDGES=[(0,1),(1,2),(3,4),(4,5),(6,7),(7,8),(0,3),(1,4),(2,5),(3,6),(4,7),(5,8)]


def integer(v,low,high):
    if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or int(v)!=v or not low<=v<=high:
        raise ValueError('导航参数必须是范围内的整数毫米或速度')
    return int(v)


def validate(data):
    expected={'grid_x','grid_y','trims','starts','station_yaw','dock_mm','route_speed','trim_speed'}
    if not isinstance(data,dict) or set(data)!=expected: raise ValueError('导航配置字段不完整')
    r=copy.deepcopy(data)
    for key in ('grid_x','grid_y'):
        if len(r[key])!=3: raise ValueError('每个道路轴需要3条坐标线')
        r[key]=[integer(v,0,3000) for v in r[key]]
        if any(b-a<200 for a,b in zip(r[key],r[key][1:])): raise ValueError('道路坐标须递增，相邻间隔至少200mm')
    for key,size,low,high in [('trims',9,-100,100),('starts',2,0,3000)]:
        if len(r[key])!=size or any(len(p)!=2 for p in r[key]): raise ValueError('节点或起点数量无效')
        r[key]=[[integer(v,low,high) for v in p] for p in r[key]]
    for key,low,high in [('station_yaw',-180,180),('dock_mm',-200,200)]:
        if len(r[key])!=5: raise ValueError('站点参数需含起点、扫码、原料、粗加工、暂存5项')
        r[key]=[integer(v,low,high) for v in r[key]]
    if r['station_yaw'][0]!=0: raise ValueError('返回起点角度固定为0')
    for key,low,high in [('route_speed',10,80),('trim_speed',5,30)]: r[key]=integer(r[key],low,high)
    return r


class Navigation:
    def __init__(self,path):
        self.path=Path(path);self.lock=threading.RLock()
        self.data=validate(dict(grid_x=[275,1200,2125],grid_y=[275,1200,2125],trims=[[0,0] for _ in range(9)],
                                starts=[[2250,150],[2250,2250]],station_yaw=[0,0,90,-90,-180],dock_mm=[0]*5,
                                route_speed=80,trim_speed=25))
        if self.path.exists(): self.data=validate(json.loads(self.path.read_text(encoding='utf-8')))

    def snapshot(self):
        with self.lock: r=copy.deepcopy(self.data)
        return dict(config=r,names=NAMES,edges=EDGES,
                    nodes=[dict(id=i+1,x=r['grid_x'][i%3],y=r['grid_y'][i//3],trim_x=r['trims'][i][0],trim_y=r['trims'][i][1]) for i in range(9)])

    def save(self,data):
        r=validate(data)
        with self.lock:
            self.path.parent.mkdir(parents=True,exist_ok=True)
            tmp=self.path.with_suffix('.tmp');tmp.write_text(json.dumps(r,indent=2),encoding='utf-8');tmp.replace(self.path)
            self.data=r

    def adopt_trim(self,node,x,y):
        node=integer(node,1,9)
        with self.lock:
            r=copy.deepcopy(self.data);r['trims'][node-1]=[integer(x,-100,100),integer(y,-100,100)]
            self.save(r)

    def header(self):
        with self.lock: r=copy.deepcopy(self.data)
        rows=['#ifndef NAVIGATION_CONFIG_H','#define NAVIGATION_CONFIG_H',
              '/* Exported by calibration web. Rebuild and flash to apply. */']
        for axis in ('x','y'):
            for n,value in enumerate(r['grid_'+axis]):rows.append('#define NAV_GRID_%s%d %d'%(axis.upper(),n,value))
        rows.append('#define NAV_POINT_INITIALIZER {'+','.join('{NAV_GRID_X%d,NAV_GRID_Y%d}'%(i%3,i//3) for i in range(9))+'}')
        for macro,key in [('NAV_TRIM_INITIALIZER','trims'),('NAV_START_INITIALIZER','starts')]:
            rows.append('#define '+macro+' {'+','.join('{%d,%d}'%tuple(p) for p in r[key])+'}')
        for macro,key in [('NAV_STATION_YAW_INITIALIZER','station_yaw'),('NAV_DOCK_INITIALIZER','dock_mm')]:
            rows.append('#define '+macro+' {'+','.join(str(v) for v in r[key])+'}')
        rows.extend(['#define NAV_WORLD_X_SIGN (-1.0f)','#define NAV_WORLD_Y_SIGN (1.0f)',
                     '#define NAV_ROUTE_SPEED %d'%r['route_speed'],'#define NAV_TRIM_SPEED %d'%r['trim_speed'],'#endif',''])
        return '\n'.join(rows)
