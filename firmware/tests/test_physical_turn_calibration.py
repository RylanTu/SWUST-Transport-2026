from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/app/main.c').read_text(encoding='utf8')
fn=c_function(s,'nav_physical_calibration_direction')
code=r'''
#include <assert.h>
#include <stdio.h>
#include "route_feed_profile.h"
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
'''+fn+r'''
int main(void){
 typedef struct {int x,y;} P;const P nodes[9]=NAV_POINT_INITIALIZER;
 const unsigned route[2][3]={{7,6,3},{3,0,1}};
 const Station from[2]={ST_ROUGH,ST_TEMP},to[2]={ST_TEMP,ST_RAW};
 for(unsigned k=0;k<2;k++) {
  RoutePathPoint points[3];RoutePathProfile p;int motor=-1;
  for(unsigned i=0;i<3;i++) {
   points[i].x=-motor*NAV_WORLD_Y_SIGN*nodes[route[k][i]].y;
   points[i].y=-motor*NAV_WORLD_X_SIGN*nodes[route[k][i]].x;
  }
  assert(route_path_build(&p,points,3,150));
  float before_in=p.parts[0].length,before_out=p.parts[2].length;
  float extra=route_smooth_extent(150)-150;
  assert(p.parts[1].ax*p.parts[1].by-p.parts[1].ay*p.parts[1].bx>0);
  int calibration=nav_physical_calibration_direction(from[k],to[k],motor);
  assert(calibration==1 && motor==-1);
  route_path_upgrade_motion_adjusted(&p,calibration,0,1,1,k==1?26:0,k==1?-30:0);
  assert(fabsf(p.parts[0].length-(before_in-extra+(k==1?0:-26)))<.01f);
  assert(fabsf(p.parts[2].length-(before_out-extra+(k==1?-30:0)))<.01f);
 }
 assert(nav_physical_calibration_direction(ST_RAW,ST_ROUGH,-1)==-1);
 puts("PASS: both station turns select physical forward-right correction without reversing motor commands");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(code,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(p/'test.c'),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
