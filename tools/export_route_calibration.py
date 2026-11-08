"""从固件实际计划导出记录表，不手工重复维护距离；仅运行宿主计算。"""
from pathlib import Path
import csv,io,subprocess,sys,tempfile
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'firmware/tests'))
from build_profile import profile_flags
source=r'''
#include <stdio.h>
#include "motion_calibration_plan.h"
int main(void){
 for(unsigned i=0;i<motion_calibration_count();i++){
  MotionCalibrationStep s;motion_calibration_step(i,&s);
  float f=s.forward_mm,r=s.lateral_mm;
  if(s.curve){float e=route_smooth_extent(NAV_CURVE_RADIUS_MM);f=s.drive*(s.entry_mm+e);r=s.drive*s.turn*(s.exit_mm+e);}
  printf("%u,%u,%s,%u,%.3f,%.3f,%.3f,%.3f,%.0f\n",MOTION_CALIBRATION_ACTION,s.id,s.name,s.group+1,f,r,s.entry_mm,s.exit_mm,s.speed);
 }
}
'''
rows=[]
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
 p=Path(folder);c=p/'export.c';exe=p/'export.exe';c.write_text(source)
 for action in (15,16,17,18):
  flags=profile_flags(p,MOTION_CALIBRATION_ACTION=action)
  subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99','-Ifirmware/app','-Ifirmware/drivers/board',*flags,str(c),'firmware/app/robot_parameters.c','-lm','-o',str(exe)],cwd=root,check=True)
  current=list(csv.reader(io.StringIO(subprocess.check_output([str(exe)],text=True))))
  rows.extend(current);print('ACTION',action,'COUNT',len(current))
with (root/'tools/路线动作标定记录.csv').open('w',encoding='utf-8-sig',newline='') as f:
 writer=csv.writer(f);writer.writerow(['模式编号','项目编号','动作','组别','理论前向mm','理论右向mm','入弯直线mm','出弯直线mm','速度参数','起点Xmm','起点Ymm','终点Xmm','终点Ymm','初始航向deg','最终航向deg','备注'])
 writer.writerows(r+['']*7 for r in rows)
