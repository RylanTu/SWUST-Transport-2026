"""Check independent first/second raw longitudinal corrections; X unchanged."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
main=read_main(ROOT/'firmware/app/main.c')
helper=main[main.index('/* NAV_TEMP_RAW_DISTANCE_BEGIN */'):main.index('/* NAV_TEMP_RAW_DISTANCE_END */')]
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_path_profile.h"
typedef enum { ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP } Station;
typedef struct { int x,y; } NavPoint;
typedef struct { uint8_t count,nodes[9]; } NavLeg;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER;
static int match_stats;
static void safe_stop(const void *stats,const char *why) {(void)stats;(void)why;assert(0);}
'''
suite=r'''
static void check(const NavLeg *leg,Station from,float expected_extra) {
    uint8_t shorten=nav_raw_longitudinal_leg(leg,from,ST_RAW),i;
    float extra=nav_raw_longitudinal_extra(from,ST_RAW);
    assert(extra==expected_extra);
    float x=0,y=0,expected_x=0,expected_y=0;
    unsigned changed=0;
    RoutePathPoint points[9];RoutePathProfile path;
    assert(shorten>0);
    assert(nav_raw_longitudinal_leg(leg,ST_TEMP,ST_START)==0);
    assert(nav_raw_longitudinal_leg(leg,ST_RAW,ST_ROUGH)>0);
    points[0].x=points[0].y=0;
    for(i=1;i<leg->count;++i) {
        float dx,dy,nx,ny;
        nx=nav_points[leg->nodes[i]].x-nav_points[leg->nodes[i-1]].x;
        ny=nav_points[leg->nodes[i]].y-nav_points[leg->nodes[i-1]].y;
        nav_road_delta(leg,i,shorten,extra,&dx,&dy);
        assert(dx==nx); /* Every lateral leg is exactly unchanged. */
        if(dy!=ny) {
            ++changed;assert(i==shorten && dy*ny>0);
            assert(fabsf(dy)-fabsf(ny)==extra);
        }
        x+=dx;y+=dy;expected_x+=nx;expected_y+=ny;
        points[i].x=-NAV_WORLD_Y_SIGN*y;
        points[i].y=-NAV_WORLD_X_SIGN*x;
        nav_road_delta(leg,i,0,0,&dx,&dy);assert(dx==nx && dy==ny);
    }
    assert(changed==(extra!=0.0f) && x==expected_x);
    assert(fabsf(y-expected_y)==fabsf(extra));
    assert(route_path_build(&path,points,leg->count,NAV_CURVE_RADIUS_MM));
    {
        float s,px=0,py=0;
        for(s=0;s<path.length;s+=.25f) {
            float tx,ty,step=fminf(.25f,path.length-s);
            route_path_tangent(&path,s+step/2,&tx,&ty);
            px+=tx*step;py+=ty*step;
        }
        assert(fabsf(px-points[leg->count-1].x)<.5f);
        assert(fabsf(py-points[leg->count-1].y)<.5f);
    }
}
int main(void) {
    const NavLeg rough_temp={3,{7,4,3}};
    const NavLeg normal={3,{3,4,1}};
    const NavLeg other={3,{3,0,1}};
    const NavLeg detour={5,{3,4,5,2,1}};
    const NavLeg long_detour={7,{3,6,7,8,5,2,1}};
    const NavLeg first_qr={3,{5,2,1}};
    const NavLeg first_alternate={3,{5,4,1}};
    const NavLeg first_joined={4,{8,5,2,1}};
    const NavLeg through_center={5,{5,8,7,4,1}};
    check(&normal,ST_TEMP,-NAV_TEMP_TO_RAW_SHORTEN_MM);
    check(&other,ST_TEMP,-NAV_TEMP_TO_RAW_SHORTEN_MM);
    check(&detour,ST_TEMP,-NAV_TEMP_TO_RAW_SHORTEN_MM);
    check(&long_detour,ST_TEMP,-NAV_TEMP_TO_RAW_SHORTEN_MM);
    check(&first_qr,ST_QR,NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM);
    check(&first_alternate,ST_QR,NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM);
    check(&first_joined,ST_START,NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM);
    check(&through_center,ST_START,NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM);
    check(&through_center,ST_TEMP,-NAV_TEMP_TO_RAW_SHORTEN_MM);
    check(&first_alternate,ST_ROUGH,NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM);
    assert(nav_raw_longitudinal_leg(&through_center,ST_START,ST_RAW)==4);
    /* Same N5 -> N2 edge, regardless of where the route began. */
    assert(nav_raw_longitudinal_leg(&first_alternate,ST_START,ST_RAW)==2);
    assert(nav_raw_longitudinal_leg(&first_alternate,ST_QR,ST_RAW)==2);
    assert(nav_raw_longitudinal_leg(&first_alternate,ST_TEMP,ST_RAW)==2);
    /* A detour's correction direction comes from the junction/raw geometry. */
    {
        NavLeg away={2,{0,3}};float x,y;
        nav_road_delta(&away,1,1,20,&x,&y);assert(x==0 && y==825);
        nav_road_delta(&away,1,1,-20,&x,&y);assert(x==0 && y==865);
    }
    assert(nav_raw_longitudinal_extra(ST_TEMP,ST_START)==0);
    assert(nav_raw_longitudinal_extra(ST_RAW,ST_ROUGH)==0);
    assert(NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM==0.0f);
    assert(NAV_TEMP_TO_RAW_SHORTEN_MM==0.0f);
    assert(nav_raw_longitudinal_leg(&rough_temp,ST_ROUGH,ST_TEMP)==0);
    assert(nav_raw_longitudinal_extra(ST_ROUGH,ST_TEMP)==0.0f);
    printf("raw arrival longitudinal: first %.1f mm; second %.1f mm; X unchanged\n",
           NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM,-NAV_TEMP_TO_RAW_SHORTEN_MM);
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    code=Path(directory)/'short.c';binary=Path(directory)/'short.exe'
    code.write_text(harness+helper+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-DNAV_POINT_CALIBRATION_MODE=0',
                    '-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),
                    str(code),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
