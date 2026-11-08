"""纯离线：真实路径函数、24项CSV、同向节点拆分、PID跨段复位。无硬件访问。"""
import csv
from pathlib import Path
import subprocess
import tempfile
from build_profile import profile_flags

ROOT = Path(__file__).resolve().parents[2]
rows = [r for r in csv.DictReader((ROOT/'tools/路线动作标定记录.csv').open(encoding='utf-8-sig'))
        if r['模式编号'] == '16']
assert len(rows) == 24
cases = []
for r in rows:
    f, l = abs(float(r['理论前向mm'])), abs(float(r['理论右向mm']))
    actual_f = abs(float(r['终点Xmm'])-float(r['起点Xmm']))
    actual_l = abs(float(r['终点Ymm'])-float(r['起点Ymm']))
    cases.append('{%s}' % ','.join(map(str, (f,l,f-actual_f,l-actual_l))))
source = r'''
#include <assert.h>
#include <stdio.h>
#include "route_measured_adjustment.h"
#include "heading_pd.h"
static const float measurements[24][4]={CASES};
int main(void){
 for(unsigned n=0;n<24;n++)for(unsigned split=0;split<2;split++)for(unsigned shifted=0;shifted<3;shifted++){
  float f=measurements[n][0],l=measurements[n][1];
  if(shifted){f=route_temp_shifted_spans[n/4][0];l=route_temp_shifted_spans[n/4][1];}
  if(shifted==2){f=route_raw_shifted_spans[n/4][0];l=route_raw_shifted_spans[n/4][1];}
  int drive=n%4<2?1:-1,turn=n%2?-1:1;
  RoutePathPoint p[4]={{0,0},{drive*f,0},{drive*f,drive*turn*l},{0,0}};
  if(split){p[3]=p[2];p[2].y*=.5f;}
  RoutePathProfile path,plain;
  assert(route_path_build(&path,p,split?4:3,150));
  route_path_upgrade_motion_adjusted(&path,drive,0,0,0,0,0);
  plain=path;
  assert(route_measured_adjust(&path,drive,200,0)==n+1);
  float x=0,y=0;
  for(unsigned i=0;i<path.count;i++){
   RoutePathPart *q=&path.parts[i];
   if(q->radius){float e=route_smooth_extent(q->radius);x+=e*(q->ax+q->bx);y+=e*(q->ay+q->by);}
   else{x+=q->length*q->ax;y+=q->length*q->ay;}
  }
  assert(fabsf(x-drive*(f+measurements[n][2]))<.01f);
  assert(fabsf(y-drive*turn*(l+measurements[n][3]))<.01f);
  assert(fabsf(path.length-plain.length-measurements[n][2]-measurements[n][3])<.01f);
  path=plain;assert(!route_measured_adjust(&path,drive,200,1));assert(path.length==plain.length);
  assert(!route_measured_adjust(&path,drive,180,0));assert(path.length==plain.length);
  path.parts[0].length+=1;assert(!route_measured_adjust(&path,drive,200,0));
 }
 HeadingPD pd={30,50};heading_pd_reset(&pd,2);
 assert(pd.previous_error==2 && pd.derivative==0);
 assert(fabsf(heading_pd_output_timed(&pd,2,3,6,100,20)-6)<.001f);
 puts("PASS 24 measured actions x split geometry, exclusions, heading derivative reset");
}
'''.replace('CASES', ',\n'.join(cases))
pid=(ROOT/'firmware/drivers/board/pid.c').read_text(encoding='utf8')
# 真实入口契约：下一段启用TIM4之前，积分、D、输出和样本时基均须重置。
reset=pid[pid.index('/* 根据当前航向初始化微分'):pid.index('PID_DIL(v_x,v_y,w,time,target);')]
for statement in ('pid->integral=0;', 'pid->output=0;',
                  'heading_pd_reset(&translation_pd,pid->error);',
                  'translation_heading_integral=0;', 'heading_sample_elapsed_ms=0;',
                  'translation_pd_target=target;', 'heading_pid_sequence=translation_imu_sequence;'):
    assert statement in reset, statement
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    p=Path(folder);c=p/'test.c';exe=p/'test.exe';c.write_text(source,encoding='utf8')
    flags=profile_flags(p,MOTION_CALIBRATION_ACTION=0)
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function',
        '-Ifirmware/drivers/board','-Ifirmware/app',*flags,str(c),'-lm','-o',str(exe)],cwd=ROOT,check=True)
    subprocess.run([str(exe)],check=True)
