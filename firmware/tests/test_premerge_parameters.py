"""Exercise linked C parameters, pulse ratios and route-offset directions."""
from pathlib import Path
import re, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
APP=ROOT/'firmware/app'
source=(APP/'robot_navigation.c').read_text(encoding='utf8')
def function(name):
    match=re.search(r'^static (?:uint8_t|float|void) '+name+r'\([^;{}]*\)\s*\{',source,re.M)
    end=match.end();depth=1
    while depth:
        depth+=(source[end]=='{')-(source[end]=='}');end+=1
    return source[match.start():end]
functions='\n'.join(function(name) for name in ('nav_raw_longitudinal_leg','nav_raw_longitudinal_extra','nav_road_delta','nav_raw_lateral_extra'))
header=r"""
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include "navigation_config.h"
typedef struct {float x,y;} NavPoint;
typedef struct {uint8_t count,nodes[9];} NavLeg;
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER;
static int match_stats;
static void safe_stop(const void *stats,const char *reason){(void)stats;(void)reason;assert(0);}
"""
suite=r"""
int main(void) {
    NavLeg routes[2]={{3,{1,4,7}},{5,{1,2,5,8,7}}};
    for(int i=0;i<2;i++) {
        unsigned leg=nav_raw_longitudinal_leg(&routes[i],ST_RAW,ST_ROUGH);
        float x,y;
        nav_road_delta(&routes[i],leg,leg,nav_raw_longitudinal_extra(ST_RAW,ST_ROUGH),&x,&y);
        assert(y==895); /* 925 mm road edge is shortened once by 30 mm. */
    }
    assert(nav_raw_longitudinal_extra(ST_START,ST_RAW)==(NAV_RATIO_TEST_MODE ? 0:30));
    assert(nav_raw_longitudinal_extra(ST_TEMP,ST_RAW)==(NAV_RATIO_TEST_MODE ? 0:-30));
    assert(nav_raw_lateral_extra(1,ST_START,ST_RAW,0)==(NAV_RAW_LATERAL_COMP_ENABLED?-80:0));
    assert(nav_raw_lateral_extra(2,ST_START,ST_RAW,0)==(NAV_RAW_LATERAL_COMP_ENABLED?-90:0));
    assert(nav_raw_lateral_extra(2,ST_TEMP,ST_RAW,1)==(NAV_RAW_LATERAL_COMP_ENABLED?90:0));
    assert(nav_raw_lateral_extra(1,ST_START,ST_RAW,1)==0);
    assert(fabs(NAV_POSITION_FORWARD_PULSES_PER_MM-10.674)<0.0001);
    assert(fabs(NAV_POSITION_LATERAL_PULSES_PER_MM-(NAV_RATIO_TEST_MODE?11.230:11.230*2.590/2.500))<0.0001);
    return 0;
}
"""
flags=dict(re.findall(r'^#define (\w+) ([01])$',(APP/'robot_build_config.h').read_text(encoding='utf8'),re.M))
with tempfile.TemporaryDirectory() as folder:
    file=Path(folder)/'test.c';file.write_text(header+functions+suite)
    for ratio,lateral in ((0,1),(1,1),(1,0)):
        selected=flags|{'NAV_RATIO_TEST_MODE':str(ratio),'NAV_RAW_LATERAL_COMP_ENABLED':str(lateral)}
        exe=Path(folder)/'test.exe'
        args=['D:/mingw64/bin/gcc.exe','-std=c99','-DROBOT_BUILD_CONFIG_H']
        args+=['-D'+key+'='+value for key,value in selected.items()]
        subprocess.run(args+['-I'+str(APP),str(file),str(APP/'robot_parameters.c'),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
print('Premerge parameters: 3 ratio/lateral combinations, road and detour directions passed')
