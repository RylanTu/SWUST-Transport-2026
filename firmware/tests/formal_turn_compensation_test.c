#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "route_feed_profile.h"
int main(void) {
 for(int sign=-1;sign<=1;sign+=2) for(int dir=-1;dir<=1;dir+=2) {
  RoutePathPoint p[3]={{0,0},{1600,0},{1600,sign*1600}};
  RoutePathProfile path;float x,y;
  assert(route_path_build(&path,p,3,150));route_path_upgrade_motion(&path,dir,0,1);
  assert(path.parts[1].smooth);route_path_position(&path,path.length,&x,&y);
  float entry=dir>0?(sign>0?-26:44):(sign>0?94:14),exit=dir>0?(sign>0?44:-6):(sign>0?44:-16);
  assert(fabsf(x-1600-entry)<.02f && fabsf(y-sign*(1600+exit))<.02f);
 }
 for(int gap=300;gap<=900;gap+=20) {
  RoutePathPoint p[5]={{0,0},{900,0},{900,gap},{1800,gap},{1800,1500}};
  RoutePathProfile path;RouteFeedProfile feed;float length=0;
  assert(route_path_build(&path,p,5,150));route_path_upgrade_motion(&path,1,0,1);
  for(unsigned i=0;i<path.count;i++){assert(path.parts[i].length>0);length+=path.parts[i].length;}
  assert(fabsf(length-path.length)<.01f);
  assert(route_feed_build(&feed,&path,200,70,900));
 }
 puts("formal turns: left/right offsets, reverse calibration, short consecutive bends and feed PASS");
}
