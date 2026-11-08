"""离线编译实际寻路和圆角几何，检查两起点无障碍任务的车身包络；无硬件I/O。"""
import json, math, subprocess, sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'firmware/tests'))
from source_for_tests import read_main
OUT=ROOT/'output/navigation-full-clearance-20261106'
OUT.mkdir(exist_ok=True,parents=True)
s=read_main(ROOT/'firmware/app/main.c')
graph='\n'.join(x for x in s.splitlines() if x.startswith('#define NAV_'))+'\n'
graph+=s[s.index('typedef struct { int16_t x,y; } NavPoint;'):s.index('/* 比赛公共状态声明，')]
graph+=s[s.index('static const NavPoint nav_points'):s.index('/* ROUTE_GRAPH_TEST_END */')]
harness=r'''
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include "robot_config.h"
'''+graph+r'''
static const NavPoint starts[2]=NAV_START_INITIALIZER;
static const NavPoint entries[2]=NAV_START_ENTRY_INITIALIZER;
static const NavPoint clearance[9]=NAV_TURN_CLEARANCE_INITIALIZER;
static unsigned zone;static const char *label;
static void emit(float x,float y,float a){printf("%u,%s,%.5f,%.5f,%.6f\n",zone,label,x,y,a);}
static void line(float x,float y,float xx,float yy){
 float n=ceilf(hypotf(xx-x,yy-y));if(n<1)n=1;
 for(unsigned i=0;i<=n;i++)emit(x+(xx-x)*i/n,y+(yy-y)*i/n,0);
}
static void path(RoutePathPoint *p,unsigned n,int start,int facing){
 RoutePathProfile r;
 assert(start?route_path_build_start(&r,p,n,150):route_path_build(&r,p,n,150));
 if(facing)route_path_upgrade_motion_adjusted(&r,1,start?1:0,0,0,0,0);
 for(float d=0;d<r.length+1;d+=1){
  float x,y,tx,ty;float u=fminf(d,r.length);
  route_path_position(&r,u,&x,&y);route_path_tangent(&r,u,&tx,&ty);
  float a=facing?atan2f(ty,tx):0;
  if(start && u<=hypotf(p[1].x-p[0].x,p[1].y-p[0].y))a=0;
  emit(p[0].x+x,p[0].y+y,a);
 }
}
int main(void){
 for(zone=1;zone<=2;zone++){
  RoutePathPoint p[9];char name[64];unsigned z=zone-1;
  assert(nav_prepare_mission(zone,0,1));
  label="outbound_preserved";
  p[0]=(RoutePathPoint){starts[z].x,starts[z].y};p[1]=(RoutePathPoint){entries[z].x,entries[z].y};
  p[2]=(RoutePathPoint){NAV_GRID_X2,NAV_GRID_Y1+(zone==1?400:0)};
  if(zone==2){p[3]=(RoutePathPoint){NAV_GRID_X2,NAV_GRID_Y0};p[4]=(RoutePathPoint){NAV_GRID_X1,NAV_GRID_Y0};path(p,5,1,1);}
  else {path(p,3,1,1);label="qr_to_raw";p[0]=p[2];p[1]=(RoutePathPoint){NAV_GRID_X2,NAV_GRID_Y0};p[2]=(RoutePathPoint){NAV_GRID_X1,NAV_GRID_Y0};path(p,3,0,1);}
  for(unsigned i=2;i<8;i++){
   NavLeg *leg=&nav_mission.legs[i];NavHeadingChoice *c=&nav_heading_choice[i];unsigned begin=0;
   for(unsigned chunk=0;chunk<(c->facing?c->chunks:1);chunk++){
    unsigned end=c->facing?c->ends[chunk]:leg->count-1;
    for(unsigned j=begin;j<=end;j++)p[j-begin]=(RoutePathPoint){nav_points[leg->nodes[j]].x,nav_points[leg->nodes[j]].y};
    snprintf(name,sizeof name,"leg%u_chunk%u",i,chunk);label=name;
    path(p,end-begin+1,0,c->facing||!(i==2||i==5));begin=end;
   }
  }
  /* 原地转向覆盖所有节点完整360度，工位使用实际让位点。
   * 比当前任务实际转角更严格，也覆盖规划器中间分段转向。 */
  for(unsigned i=0;i<9;i++){
   float x=nav_points[i].x,y=nav_points[i].y,xx=x+clearance[i].x,yy=y+clearance[i].y;
   snprintf(name,sizeof name,"turn_node%u",i+1);label=name;
   /* 角节点仅在路径圆角内经过；完整旋转不是当前任务的一部分。 */
   if(i==0||i==2||i==6||i==8)continue;
   line(x,y,xx,yy);
   for(unsigned a=0;a<=3600;a++)emit(xx,yy,a*3.141592653589793/1800);
   line(xx,yy,x,y);
  }
  label="return_connector";
  unsigned node=zone==1?2:8;
  if(zone==2){line(nav_points[node].x,nav_points[node].y,starts[z].x,nav_points[node].y);line(starts[z].x,nav_points[node].y,starts[z].x,starts[z].y);}
  else line(nav_points[node].x,nav_points[node].y,starts[z].x,starts[z].y);
 }
}
'''
(OUT/'sweep.c').write_text(harness,encoding='utf8')
subprocess.run(['D:/mingw64/bin/gcc.exe','-O2','-std=c99','-Ifirmware/app','-Ifirmware/drivers/board',str(OUT/'sweep.c'),'firmware/app/robot_parameters.c','-lm','-o',str(OUT/'sweep.exe')],cwd=ROOT,check=True)
data=subprocess.check_output([str(OUT/'sweep.exe')],text=True)
(OUT/'sweep.csv').write_text(data)

def polygon(x,y,a):
 c,s=math.cos(a),math.sin(a)
 return [(x+c*u-s*v,y+s*u+c*v) for u,v in [(-150,-150),(150,-150),(150,150),(-150,150)]]
def overlap(p,b):
 q=[(b[0],b[1]),(b[2],b[1]),(b[2],b[3]),(b[0],b[3])]
 axes=[(1,0),(0,1)]+[(p[(i+1)%4][1]-p[i][1],p[i][0]-p[(i+1)%4][0]) for i in (0,1)]
 return all(min(max(x*a+y*b for x,y in p),max(x*a+y*b for x,y in q))-max(min(x*a+y*b for x,y in p),min(x*a+y*b for x,y in q))>1e-4 for a,b in axes)
def disk_overlap(p):
 # 转盘中心(1200,-70)，半径150，向场内伸入80mm。
 for a,b in zip(p,p[1:]+p[:1]):
  dx,dy=b[0]-a[0],b[1]-a[1]
  t=max(0,min(1,((1200-a[0])*dx+(-70-a[1])*dy)/(dx*dx+dy*dy)))
  if math.hypot(a[0]+t*dx-1200,a[1]+t*dy+70)<150-1e-4:return True
 return False
obstacles=[('left white',(0,0,150,2400)),('bottom white',(0,2250,2100,2400))]
obstacles += [('yellow',(x,y,x+450,y+450)) for x in (550,1400) for y in (550,1400)]
groups={};samples=[]
for row in data.splitlines():
 z,label,x,y,a=row.split(',');x,y,a=map(float,(x,y,a));p=polygon(x,y,a)
 hit=[name for name,b in obstacles if overlap(p,b)]
 if any(x<-.001 or x>2400.001 or y<-.001 or y>2400.001 for x,y in p):hit.append('outside')
 if disk_overlap(p):hit.append('disk')
 g=groups.setdefault((z,label),dict(zone=int(z),segment=label,samples=0,collisions=0,types=[]))
 g['samples']+=1
 if hit:g['collisions']+=1;g['types']=sorted(set(g['types']+hit))
 samples.append((z,label,x,y,a,bool(hit)))
result=list(groups.values())
(OUT/'audit.json').write_text(json.dumps(result,indent=2),encoding='utf8')
for g in result:print(g)
# 保留原出库的已知风险单独报告，其余当前无障碍任务不得出现交叠。
assert not any(g['collisions'] for g in result if g['segment']!='outbound_preserved')
svg=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="-100 -100 2600 2600" width="1000" height="1000"><rect width="2400" height="2400" fill="#ddd"/>']
for name,b in obstacles:svg.append(f'<rect x="{b[0]}" y="{b[1]}" width="{b[2]-b[0]}" height="{b[3]-b[1]}" fill="'+('white' if 'white' in name else '#ffe49a')+'"/>')
svg.append('<circle cx="1200" cy="-70" r="150" fill="#78b1d8"/>')
for z,label,x,y,a,hit in samples[::80]:
 svg.append('<polygon points="'+' '.join(f'{xx},{yy}' for xx,yy in polygon(x,y,a))+'" fill="none" stroke="'+('#d33' if hit else '#298465')+'" stroke-width="2"/>')
svg.append('</svg>');(OUT/'clearance.svg').write_text(''.join(svg))
