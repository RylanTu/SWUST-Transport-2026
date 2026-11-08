"""圆角70/80档离线比较：实际几何、端点、时间与角速度前馈；不代表实车响应。"""
from pathlib import Path
import tempfile,subprocess
root=Path(__file__).resolve().parents[2]
source=r'''
#include <assert.h>
#include <stdio.h>
#include "route_feed_profile.h"
#include "route_facing_profile.h"
int main(void){
 for(int direction=-1;direction<=1;direction+=2)for(int side=-1;side<=1;side+=2){
  RoutePathPoint points[3]={{0,0},{1400,0},{1400,side*1400}};
  RoutePathProfile path;RouteFeedProfile feed;
  float old_ms=0;
  assert(route_path_build(&path,points,3,150));
  route_path_upgrade_motion_adjusted(&path,direction,0,NAV_CURVE_DISTANCE_COMP_ENABLED,0,0,0);
  for(int speed=70;speed<=80;speed+=10){
   assert(route_feed_build_scan_corner_soft(&feed,&path,NAV_ROUTE_SPEED,speed,
    NAV_ROUTE_RAMP_MS,0,speed,0,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,
    NAV_CENTER_CURVE_BRAKE_MS,NAV_CENTER_CURVE_RAMP_MS));
   for(int tick=20;tick<=25;tick+=5){
    float ff_peak=0,previous=0,sum=0;
    for(float t=0;t<feed.total_ms;t+=tick){
     float s=route_feed_distance(&feed,t),end=route_feed_distance(&feed,t+tick);
     assert(s>=previous-.001f && end>=s);sum+=end-s;previous=end;
     float ff=route_facing_yaw_feedforward(&path,s,end,NAV_CURVE_HEADING_BLEND_MM,tick,NAV_CURVE_YAW_FF_RPM_PER_DEG_S);
     assert(isfinite(ff));ff_peak=fmaxf(ff_peak,fabsf(ff));
    }
    assert(fabsf(sum-path.length)<.1f);
    assert(ff_peak+NAV_HEADING_MAX_OUTPUT<NAV_TURN_MAX_OUTPUT);
    printf("dir=%d side=%d speed=%d tick=%d total_ms=%.1f ff_peak=%.2f\n",direction,side,speed,tick,feed.total_ms,ff_peak);
   }
   float x,y;route_path_position(&path,path.length,&x,&y);
   assert(fabsf(x-1400)<.01f && fabsf(y-side*1400)<.01f);
   if(speed==70)old_ms=feed.total_ms;else assert(feed.total_ms<old_ms);
  }
 }
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);c=p/'speed.c';exe=p/'speed.exe';c.write_text(source)
 subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror','-Wno-unused-function','-I'+str(root/'firmware/app'),'-I'+str(root/'firmware/drivers/board'),str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
