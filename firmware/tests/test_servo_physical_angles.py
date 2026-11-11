from pathlib import Path
import re,subprocess,tempfile,sys
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/drivers/board/PWM.c').read_bytes().decode('latin1')
def function(name):
 m=re.search(r'void '+name+r'\([^;]*?\)\s*\{',s);a=s.index('{',m.start());depth=1;i=a+1
 while depth:
  depth+=(s[i]=='{')-(s[i]=='}');i+=1
 return s[m.start():i]
yaw='static '+function('set_yuantai_profile')+function('set_yuantai_Angle')+function('set_yuantai_rate')+function('servo_update')
for name in ('set_yuantai_Angle','set_zhuashou_Angle','set_wukuaipingtai_Angle'):
 assert '-=' not in function(name),name
harness=r"""
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "servo_motion_profile.h"
#define ARM_SERVO_RATE_DEG_S 400.0f
typedef struct {float target_angle,current_angle,start_angle;int time,t,moving_flag;void (*SetServoAngle)(float);} Servo_t;
static void write_angle(float a){(void)a;}
static Servo_t yuantai;
static int dynamic_yaw_active;
static float yaw_profile_ramp=0.15f;
static uint32_t irq_mask;
static uint32_t __get_PRIMASK(void){return irq_mask;}
static void __disable_irq(void){irq_mask=1;}
static void __set_PRIMASK(uint32_t m){irq_mask=m;}
"""
suite=r"""
int main(void) {
 /* 放置两端更柔和，时长同步增加，峰值速度仍为400度/秒。 */
 float r=ARM_PLACE_RAMP_FRACTION;
 float duration=servo_profile_duration_ramp(180,400,100,r);
 float ramp_previous=0;
 assert(r>SERVO_RAMP_FRACTION && r<0.5f);
 assert(fabsf(duration-(180000.0f/(400.0f*(1.0f-r))))<0.01f);
 for(int i=1;i<=1000;i++) {
   float t=i/1000.0f, value=servo_profile_position_ramp(t,r);
   assert(value>=ramp_previous && value<=1);
   assert((value-ramp_previous)*180/(duration/1000000.0f)<400.1f);
   ramp_previous=value;
 }
 assert(ramp_previous==1);

 float cases[]={0,25.8f,30,54.9f,134,182,229,360};
 for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);i++) {
  dynamic_yaw_active=1;
  set_yuantai_Angle(cases[i],100);
  assert(!dynamic_yaw_active);
  assert(yuantai.target_angle==cases[i] && fabsf(yuantai.time-servo_profile_duration(fabsf(cases[i]),400,100))<1.01f);
 }
 for(int i=0;i<2;i++) {
  irq_mask=i;yuantai.current_angle=73.1f;
  set_yuantai_rate(283.5f,300);
  assert(irq_mask==(unsigned)i);
  assert(yuantai.time>=servo_profile_duration(210.4f,300,100));
  set_yuantai_rate(283.5f,800);
  assert(yuantai.time>=servo_profile_duration(210.4f,400,100));
  set_yuantai_rate(400,400);assert(yuantai.target_angle==360);
  set_yuantai_rate(NAN,400);assert(yuantai.target_angle==360);
 }
 yuantai.SetServoAngle=write_angle;yuantai.current_angle=73.1f;yuantai.target_angle=73.1f;yuantai.moving_flag=0;
 set_yuantai_rate(283.5f,400);
 float previous=yuantai.current_angle;int steps=0;
 while(yuantai.moving_flag) {
  servo_update(&yuantai);
  assert(yuantai.current_angle>previous);
  assert(yuantai.current_angle-previous<=8.01f);
  if(++steps==1)assert(yuantai.current_angle<283.5f);
  previous=yuantai.current_angle;
  assert(steps<100);
 }
 assert(steps>20 && fabsf(previous-283.5f)<.01f);
 float speed=0, angle=300.0f;
 for(int i=0;i<80 && angle!=267.0f;i++) {
  float old_speed=speed;
  float step=servo_tracking_step(267.0f-angle,&speed,180.0f,900.0f,.02f);
  if(i==0)assert(fabsf(step-.0f)<=.361f);
  assert(fabsf(step)<=3.601f && step<0.0f);
  assert(fabsf(speed-old_speed)<=18.01f);
  angle+=step;
 }
 assert(fabsf(angle-267.0f)<.001f && speed==0.0f);
 speed=90.0f;
 assert(servo_tracking_step(-10.0f,&speed,180.0f,900.0f,.02f)>0.0f);
 assert(fabsf(speed-72.0f)<.01f);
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
