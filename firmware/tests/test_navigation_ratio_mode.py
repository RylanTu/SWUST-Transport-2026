"""Compile both configurations; test actual map vectors and pulse coefficients."""
from pathlib import Path
import subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
def section(start,end):
    return source[source.index(start)+len(start):source.index(end)]
def function(name):
    start=source.index('static float '+name+'(')
    return source[start:source.index('\n}',start)+3]
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include "navigation_config.h"
#include "start_projection_config.h"
typedef struct {float x,y;} NavPoint;
typedef struct {uint8_t count,nodes[9];} NavLeg;
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER;
static int match_stats;
static void safe_stop(const void *s,const char *r){(void)s;(void)r;assert(0);}
'''
suite=r'''
int main(void) {
 assert(fabs(NAV_POSITION_FORWARD_PULSES_PER_MM-
   CAR_Y_PULSES_PER_MM*NAV_FORWARD_DISTANCE_SCALE/2.500)<.0001);
 assert(fabs(NAV_POSITION_LATERAL_PULSES_PER_MM-
   CAR_X_PULSES_PER_MM*NAV_LATERAL_DISTANCE_SCALE/2.500)<.0001);
#if NAV_RATIO_TEST_MODE
 assert(!VISION_MECHANICAL_CALIBRATION_MODE && !NAV_DISTANCE_TEST_MODE);
 assert(!BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE && !RAW_GRAB_DEBUG_MODE);
 assert(!IMU_CALIBRATION_MODE && !WHEEL_CALIBRATION_MODE);
 assert(!nav_raw_longitudinal_extra(ST_START,ST_RAW));
 assert(!nav_raw_longitudinal_extra(ST_TEMP,ST_RAW));
 assert(NAV_POSITION_FORWARD_PULSES_PER_MM==CAR_Y_PULSES_PER_MM);
 assert(NAV_POSITION_LATERAL_PULSES_PER_MM==CAR_X_PULSES_PER_MM);
 assert(NAV_FORWARD_DISTANCE_SCALE==2.500f && NAV_LATERAL_DISTANCE_SCALE==2.500f);
 assert(1000*NAV_POSITION_FORWARD_PULSES_PER_MM==10674.0f);
 assert(1000*NAV_POSITION_LATERAL_PULSES_PER_MM==11230.0f);
#else
 assert(VISION_MECHANICAL_CALIBRATION_MODE==1);
 assert(NAV_FORWARD_DISTANCE_SCALE==2.500f && NAV_LATERAL_DISTANCE_SCALE==2.590f);
 assert(nav_raw_longitudinal_extra(ST_START,ST_RAW)==30);
 assert(nav_raw_longitudinal_extra(ST_TEMP,ST_RAW)==-30);
#endif
 assert(NAV_RAW_ROUTE_COMP_ENABLED);
 assert(NAV_TEMP_ROAD_INSET_MM==45 && NAV_CURVE_TRACK_OFFSET_MM==20);
 assert(NAV_PARK_FORWARD_EXTRA_MM==20 && NAV_PARK_LEFT_EXTRA_MM==10);
 assert(NAV_CENTER_TURN_APPROACH_SHORTEN_MM==25);
 assert(nav_raw_lateral_extra(1,ST_START,ST_RAW,0)==(NAV_RAW_LATERAL_COMP_ENABLED?-60:0));
 assert(nav_raw_lateral_extra(2,ST_START,ST_RAW,0)==(NAV_RAW_LATERAL_COMP_ENABLED?-80:0));
 assert(nav_raw_lateral_extra(2,ST_TEMP,ST_RAW,1)==(NAV_RAW_LATERAL_COMP_ENABLED?80:0));
 assert(nav_raw_lateral_extra(1,ST_TEMP,ST_RAW,1)==(NAV_RAW_LATERAL_COMP_ENABLED?80:0));
 assert(nav_raw_lateral_extra(2,ST_START,ST_ROUGH,0)==0);
 assert(nav_raw_lateral_extra(2,ST_START,ST_RAW,1)==0);
 /* Corner shortening remains active in both directions and both modes. */
 NavLeg legs[2]={{3,{1,4,3}},{3,{3,4,1}}};
 for(unsigned i=0;i<2;i++) {
  assert(nav_raw_longitudinal_leg(&legs[i],ST_TEMP,ST_RAW)>0);
  assert(nav_raw_lateral_leg(&legs[i],0)==0);
  float x,y;nav_travel_delta(&legs[i],1,0,0,0,0,&x,&y);
  float nominal=hypot(nav_points[legs[i].nodes[1]].x-nav_points[legs[i].nodes[0]].x,
                      nav_points[legs[i].nodes[1]].y-nav_points[legs[i].nodes[0]].y);
  assert(fabs(hypot(x,y)-(nominal-NAV_CENTER_TURN_APPROACH_SHORTEN_MM))<.001);
 }
 assert(NAV_HEADING_KP==4.0f && NAV_HEADING_KD==7.5f);
 assert(NAV_CURVE_ENABLED==1 && NAV_CURVE_SPEED==100);
 return 0;
}
'''
helpers=section('/* NAV_TEMP_RAW_DISTANCE_BEGIN */','/* NAV_TEMP_RAW_DISTANCE_END */')
helpers+=function('nav_raw_lateral_extra')
helpers+=section('/* NAV_LATERAL_ROUTE_BEGIN */','/* NAV_LATERAL_ROUTE_END */')
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 c=Path(folder)/'ratio.c';exe=Path(folder)/'ratio.exe';c.write_text(harness+helpers+suite)
 for flags in [['-DNAV_RATIO_TEST_MODE=0'],[],
               ['-DNAV_RATIO_TEST_MODE=0','-DNAV_RAW_LATERAL_COMP_ENABLED=0'],
               ['-DNAV_RATIO_TEST_MODE=1','-DNAV_RAW_LATERAL_COMP_ENABLED=0'],
               ['-DNAV_RATIO_TEST_MODE=1',
               '-DNAV_FORWARD_DISTANCE_SCALE=9.000f','-DNAV_LATERAL_DISTANCE_SCALE=8.000f']]:
  subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',*flags,
                  '-I',str(ROOT/'firmware/app'),str(c),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
print('Ratio/lateral switches: independent raw lateral gate; forward/backward, road, parking and corner settings retained')
