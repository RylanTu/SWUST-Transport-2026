"""Check the measured terminal correction in every incoming road direction."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile

ROOT=Path(__file__).resolve().parents[2]
main=read_main(ROOT/'firmware/app/main.c')
start=main.index('static void nav_compensate_raw_arrival(')
function=main[start:main.index('static void nav_undo_node_trim(',start)]
harness=r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_path_profile.h"
#define NAV_POINT_CALIBRATION_MODE 0
typedef enum { ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP } Station;
'''
suite=r'''
int main(void) {
    float x,y;unsigned direction;
    for(direction=0;direction<4;++direction) {
        x=direction==0 ? 925:direction==1 ? -925:0;
        y=direction==2 ? 925:direction==3 ? -925:0;
        nav_compensate_raw_arrival(ST_RAW,&x,&y);
        assert(fabsf(hypotf(x,y)-(925+NAV_RAW_APPROACH_EXTRA_MM))<.01f);
        if(direction==0)assert(x>0 && y==0);
        if(direction==1)assert(x<0 && y==0);
        if(direction==2)assert(y>0 && x==0);
        if(direction==3)assert(y<0 && x==0);
    }
    x=-925;y=0;nav_compensate_raw_arrival(ST_ROUGH,&x,&y);assert(x==-925 && y==0);
    nav_compensate_raw_arrival(ST_TEMP,&x,&y);assert(x==-925 && y==0);
    x=y=0;nav_compensate_raw_arrival(ST_RAW,&x,&y);assert(x==0 && y==0);
    {
        RoutePathPoint points[]={{0,0},{925,0},{925,-925}};
        RoutePathProfile path;float dx=0,dy=-925,s,px=0,py=0;
        nav_compensate_raw_arrival(ST_RAW,&dx,&dy);
        points[2].x=points[1].x+dx;points[2].y=points[1].y+dy;
        assert(route_path_build(&path,points,3,80));
        for(s=0;s<path.length;s+=.25f) {
            float tx,ty,step=fminf(.25f,path.length-s);
            route_path_tangent(&path,s+step/2,&tx,&ty);px+=tx*step;py+=ty*step;
        }
        assert(fabsf(px-925)<.5f && fabsf(py+925+NAV_RAW_APPROACH_EXTRA_MM)<.5f);
        assert(path.count==3 && path.parts[1].radius==80);
    }
    puts("raw arrival: configured terminal offset, direction preserved, other stations unchanged");
    return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    code=Path(directory)/'arrival.c';binary=Path(directory)/'arrival.exe'
    code.write_text(harness+function+suite,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function','-I',str(ROOT/'firmware/app'),
                    '-I',str(ROOT/'firmware/drivers/board'),str(code),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)
