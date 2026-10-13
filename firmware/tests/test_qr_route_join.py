"""Compile and exercise the production QR route join against the real planner."""
from source_for_tests import read_main
from pathlib import Path
import subprocess
import tempfile
import re


ROOT = Path(__file__).resolve().parents[2]
MAIN = read_main(ROOT / 'firmware/app/main.c')
NAV = (ROOT / 'firmware/app/navigation_config.h').read_text(encoding='utf-8')
internal=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
GRAPH = '\n'.join(line for line in internal.splitlines() if line.startswith('#define NAV_'))+'\n'
GRAPH += internal[internal.index('typedef struct { int16_t x,y; } NavPoint;'):internal.index('/* 比赛公共状态声明，')]
GRAPH += MAIN[MAIN.index('static const NavPoint nav_points'):MAIN.index('/* ROUTE_GRAPH_TEST_END */')]
JOIN = MAIN[MAIN.index('static uint8_t nav_join_qr_route('):
            MAIN.index('uint8_t navigate_start_to_qr(',
                       MAIN.index('static uint8_t nav_join_qr_route('))]

HARNESS = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "route_path_profile.h"
typedef struct {
    uint8_t locked, start_zone;
    uint32_t obstacle_mask;
} RouteConfig;
enum { ST_START, ST_QR, ST_RAW, ST_ROUGH, ST_TEMP };
static const NavPoint nav_node_trims[9] = NAV_TRIM_INITIALIZER;
static const float nav_dock_mm[5] = NAV_DOCK_INITIALIZER;
static uint8_t nav_current_node;
'''

SUITE = r'''
int main(void)
{
    RouteConfig config = {1,2,0};
    NavLeg joined;
    uint32_t mask;
    unsigned tested = 0;
    nav_current_node = 8;
    assert(nav_prepare_mission(2,0,0));
    assert(nav_cached_leg(2,0,8,5) != NULL);
    assert(nav_join_qr_route(&config,&joined));
    assert(joined.count == 4);
    assert(joined.nodes[0] == 8 && joined.nodes[1] == 5 &&
           joined.nodes[2] == 2 && joined.nodes[3] == 1);
    config.start_zone = 1;
    nav_current_node = 2;
    assert(nav_prepare_mission(1,0,0));
    assert(!nav_join_qr_route(&config,&joined)); /* reverses at QR */
    config.start_zone = 2;
    nav_current_node = 8;
    /* Block QR-to-node-2: the real planner turns left at QR instead. */
    config.obstacle_mask = 1UL << 17;
    assert(nav_prepare_mission(2,config.obstacle_mask,0));
#if NAV_CURVE_ENABLED
    assert(nav_join_qr_route(&config,&joined));
    assert(joined.count == 4 && joined.nodes[0] == 8 &&
           joined.nodes[1] == 5 && joined.nodes[2] == 4 && joined.nodes[3] == 1);
#else
    assert(!nav_join_qr_route(&config,&joined));
#endif
    for (mask=0;mask<2048;mask++) {
        config.obstacle_mask = mask;
        if (!nav_prepare_mission(2,mask,0)) continue;
        {
            unsigned leg_index;
            for(leg_index=0;leg_index<NAV_LEG_COUNT;++leg_index) {
                const NavLeg *leg=&nav_mission.legs[leg_index];
                RoutePathPoint points[9]; RoutePathProfile profile;
                float x=0,y=0; unsigned part,node;
                for(node=0;node<leg->count;++node) {
                    points[node].x=nav_points[leg->nodes[node]].x;
                    points[node].y=nav_points[leg->nodes[node]].y;
                }
                assert(route_path_build(&profile,points,leg->count,80));
                for(part=0;part<profile.count;++part) {
                    const RoutePathPart *p=&profile.parts[part];
                    if(p->radius>0) {
                        x+=p->radius*(p->ax+p->bx);
                        y+=p->radius*(p->ay+p->by);
                    } else { x+=p->length*p->ax; y+=p->length*p->ay; }
                }
                assert(fabsf(x-(points[leg->count-1].x-points[0].x))<0.01f);
                assert(fabsf(y-(points[leg->count-1].y-points[0].y))<0.01f);
                route_path_tangent(&profile,profile.length/2,&x,&y);
                assert(fabsf(x*x+y*y-1)<0.001f);
            }
        }
        if (nav_join_qr_route(&config,&joined)) {
            unsigned i;
            assert(joined.count <= 9 && joined.nodes[0] == 8 &&
                   joined.nodes[joined.count-1] == 1);
            for (i=1;i<joined.count;i++)
                assert(nav_edge_open(mask,joined.nodes[i-1],joined.nodes[i]));
            tested++;
        }
    }
    assert(tested > 0);
    printf("QR continuous route (curves=%u): %u valid obstacle configurations\n",
           NAV_CURVE_ENABLED, tested);
    return 0;
}
'''


def test_joined_route():
    with tempfile.TemporaryDirectory(prefix='swust-qr-route-') as directory:
        c_path = Path(directory) / 'qr_route.c'
        exe_path = Path(directory) / 'qr_route.exe'
        for curves in (1, 0):
            nav = NAV
            flags=dict(re.findall(r'^#define (\w+) ([01])$',
                (ROOT/'firmware/app/robot_build_config.h').read_text(encoding='utf-8'),re.M))
            flags['NAV_CURVE_ENABLED']=str(curves)
            defines=['-DROBOT_BUILD_CONFIG_H']+['-D'+k+'='+v for k,v in flags.items()]
            source = ('#include <stdint.h>\n#include <stdlib.h>\n' + nav + '\n' +
                      GRAPH + '\n' + HARNESS + JOIN + SUITE)
            c_path.write_text(source, encoding='utf-8')
            subprocess.run(['gcc', '-std=c99', '-Wall', '-Wextra', '-Werror',
                            '-Wno-unused-function',
                            '-I', str(ROOT / 'firmware/drivers/board'),
                            '-I', str(ROOT / 'firmware/app'),
                            str(c_path), str(ROOT/'firmware/app/robot_parameters.c'),
                            '-lm', '-o', str(exe_path)]+defines, check=True)
            subprocess.run([str(exe_path)], check=True)


if __name__ == '__main__':
    test_joined_route()
