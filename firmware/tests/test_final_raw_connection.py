"""决赛作业点及首次补偿回归；只编译主机测试，不连接硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

root = Path(__file__).resolve().parents[2]
source = (root / 'firmware/app/main.c').read_text(encoding='utf8')
code = '''
#include <assert.h>
#include "robot_config.h"
typedef struct {int start_zone;} RouteConfig;
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
static int current_station;
''' + c_function(source, 'nav_raw_arrival_extra_x') + '''
int main(void) {
    RouteConfig a={1}, b={2};
    assert(BASIC_MOTION_ONLY==0 && NAV_ARM_PREPARATION_ACTIVE);
    assert(NAV_TASK_SCAN_ENABLED && NAV_MOTION_STATION_VISION);
    assert(NAV_RAW_TASK_X==1100 && NAV_GRID_X1==1195);
    assert(NAV_QR_TASK_Y==1300 && NAV_RAW_DEPARTURE_X_MM==95);
    for(current_station=ST_START;current_station<=ST_TEMP;current_station++) {
        assert(nav_raw_arrival_extra_x(&a)==0);
        assert(nav_raw_arrival_extra_x(&b)==(current_station<=ST_QR?-10:0));
    }
    return 0;
}
'''
# 到站状态更新前保存首次补偿，两个路径分支都复用，不能漏掉分段路径。
body = c_function(source, 'nav_go_path')
assert body.index('raw_arrival_extra_x=nav_raw_arrival_extra_x(config)') < body.index('current_station = target')
assert 'nav_path_axes(raw_arrival_extra_x,0,' in body
assert 'nav_road_axes(raw_arrival_extra_x,0,' in body
assert 'target==ST_RAW && !nav_raw_task_offset_active' in body
leave = c_function(source, 'nav_leave_station')
assert 'nav_road_axes(NAV_RAW_DEPARTURE_X_MM,0,' in leave
assert 'nav_raw_task_offset_active=0' in leave
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    c = Path(folder)/'test.c'
    exe = Path(folder)/'test.exe'
    c.write_text(code, encoding='utf8')
    subprocess.run(['gcc','-std=c99','-Ifirmware/app',str(c),'-o',str(exe)],cwd=root,check=True)
    subprocess.run([str(exe)],check=True)
print('PASS: full match, both starts, first/repeated arrivals, common compensation and departure')

# 非零正负修正：执行真实选择函数和道路增量函数，确认只改一段Y运动。
return_code = '''
#include <assert.h>
#include <math.h>
#include "robot_config.h"
#ifdef TEST_NONZERO
#undef NAV_START1_RAW_RETURN_EXTRA_Y_MM
#undef NAV_START2_RAW_RETURN_EXTRA_Y_MM
#define NAV_START1_RAW_RETURN_EXTRA_Y_MM 12.0f
#define NAV_START2_RAW_RETURN_EXTRA_Y_MM (-7.0f)
#endif
typedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;
typedef struct {int start_zone;} RouteConfig;
typedef struct {int x,y;} NavPoint;
typedef struct {int count;int nodes[3];} NavLeg;
static const NavPoint nav_points[9]=NAV_POINT_INITIALIZER;
static int match_stats;
static void safe_stop(void *s,const char *m){(void)s;(void)m;assert(0);}
''' + c_function(source,'nav_raw_return_extra_y') + c_function(source,'nav_road_delta') + '''
int main(void){
    NavLeg leg={2,{4,1}};
    for(int z=1;z<=2;z++){
        RouteConfig c={z};
        float gain=z==1?NAV_START1_RAW_RETURN_EXTRA_Y_MM:NAV_START2_RAW_RETURN_EXTRA_Y_MM;
        for(int from=ST_START;from<=ST_TEMP;from++)
            for(int to=ST_START;to<=ST_TEMP;to++)
                assert(nav_raw_return_extra_y(&c,(Station)from,(Station)to)==
                       (from==ST_TEMP && to==ST_RAW?gain:0));
        float dx,dy;
        nav_road_delta(&leg,1,1,-gain,&dx,&dy);
        assert(dx==0 && fabsf(dy-(nav_points[1].y-nav_points[4].y+gain))<.001f);
        assert(nav_points[1].x==1195 && NAV_RAW_TASK_X==1100);
        assert(NAV_RAW_DEPARTURE_X_MM==95);
    }
}
'''
assert 'nav_raw_return_extra_y(config,current_station,target)' in body
assert body.index('nav_raw_return_extra_y(config,current_station,target)') < body.index('current_station = target')
assert 'nav_raw_return_extra_y' not in leave
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    c=Path(folder)/'return.c'
    exe=Path(folder)/'return.exe'
    c.write_text(return_code,encoding='utf8')
    for flags in ([],['-DTEST_NONZERO']):
        subprocess.run(['gcc','-std=c99','-Ifirmware/app',*flags,str(c),'-o',str(exe)],cwd=root,check=True)
        subprocess.run([str(exe)],check=True)
print('PASS: second-return zero/positive/negative gains, independent starts, nominal coordinates unchanged')
