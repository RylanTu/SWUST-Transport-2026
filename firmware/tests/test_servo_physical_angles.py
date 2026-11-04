from pathlib import Path
import re,subprocess,tempfile,sys
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/PWM.c').read_bytes().decode('latin1')
def function(name):
 m=re.search(r'void '+name+r'\([^;]*?\)\s*\{',s);a=s.index('{',m.start());depth=1;i=a+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[m.start():i]
yaw=function('set_yuantai_Angle')
for name in ('set_yuantai_Angle','set_zhuashou_Angle','set_wukuaipingtai_Angle'):
 assert '-=' not in function(name),name
harness=r"""
#include <assert.h>
#include <math.h>
#include "servo_motion_profile.h"
#define ARM_SERVO_RATE_DEG_S 400.0f
typedef struct {float target_angle,time,current_angle,start_angle,t;int moving_flag;} Servo_t;
static Servo_t yuantai;
static int dynamic_yaw_active;
"""
suite=r"""
int main(void) {
 float cases[]={0,25.8f,30,54.9f,134,182,229,360};
 for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);i++) {
  dynamic_yaw_active=1;
  set_yuantai_Angle(cases[i],100);
  assert(!dynamic_yaw_active);
  assert(yuantai.target_angle==cases[i] && fabsf(yuantai.time-servo_profile_duration(fabsf(cases[i]),400,100))<.01f);
 }
 return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'servo.c';exe=Path(d)/'servo.exe';c.write_text(harness+yaw+suite,encoding="utf-8")
 subprocess.run(['gcc','-I'+str(ROOT/'firmware/drivers/board'),'-I'+str(ROOT/'firmware/app'),str(c),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
if (ROOT/'vision/placement_calibration.py').exists():
 sys.path.insert(0,str(ROOT/'vision'))
 from placement_calibration import defaults,header
 data=defaults();data['rough_flat'][0]['yaw_actual_deg']=123.4
 text=header(data)
 assert '123.4f' in text and '131.3f' not in text
 assert '+7.9' not in text
print('Servo units: direct 0..360 output targets and physical-angle web export passed')
