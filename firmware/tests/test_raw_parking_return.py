"""用当前固件停车几何验证回车轨迹；仅主机编译，不连接设备。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function
from build_profile import profile_flags

root = Path(__file__).resolve().parents[2]
verify = c_function((root/'firmware/tests/test_raw_return_fast.c').read_text(encoding='utf8'), 'verify')
code = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "raw_return_planner.h"
''' + verify + r'''
int main(void){
    RawReturnGeometry g={RAW_RETURN_DISK_CENTER_X_MM,RAW_RETURN_DISK_CENTER_Y_MM,
        RH_REACH_OFFSET_MM,RH_REACH_PER_PUSH,ARM_FORWARD_YAW_DEG,1,
        1,200,0,360,100,RAW_RETURN_CLEARANCE_MM,3,0,600,400,223.5f,55};
    const float phases[3]={180,60,-60};
    unsigned count=0,slot;
    assert(NAV_GRID_Y0-250==RAW_DISK_FIELD_INTRUSION_MM-90);
    assert(fabsf(g.cx-232.6227512f)<.001f);
    for(unsigned i=0;i<3;i++)for(int offset=-10;offset<=10;offset+=5)
    for(int radius=90;radius<=110;radius+=5){
        RawReturnPlan plan={0};
        float a=(phases[i]+offset)*.0174532925199433f;
        float x=g.cx+radius*cosf(a),y=g.cy+radius*sinf(a);
        float push=(hypotf(x,y)-g.base)/g.scale;
        float yaw=g.zero+atan2f(y,x)*57.2957795131f;
        if(push<g.push_min||push>g.push_max)continue; /* 超行程不冒充可达。 */
        assert(raw_return_fixed_slot(push,yaw,55,155.2f,&g,&plan,&slot));
        assert(slot==i);
        verify(&plan,&g,2);
        assert(plan.count==(i==1?4U:3U));
        assert(!isfinite(plan.gap)); /* 固定路径不伪造在线净空。 */
        if(offset==0 && radius==100) {
            RawReturnGeometry moving=g; RawReturnPlan copy=plan;
            moving.omega_deg_s=60;
            assert(raw_return_candidate(&copy,&moving,a,0,100,0));
        }
        count++;
    }
    assert(count>60);
    printf("intrusion %d mm, nav Y %d mm: %u reachable returns passed\n",
           RAW_DISK_FIELD_INTRUSION_MM,NAV_GRID_Y0,count);
    return 0;
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
    p=Path(d);c=p/'parking.c';exe=p/'parking.exe';c.write_text(code,encoding='utf8')
    for intrusion in (75,80,85):
        flags=profile_flags(p,RAW_DISK_FIELD_INTRUSION_MM=intrusion)
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Wno-unused-function',
                        '-Ifirmware/app',*flags,str(c),'-lm','-o',str(exe)],cwd=root,check=True)
        subprocess.run([str(exe)],check=True)
