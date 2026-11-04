"""末段预览方向保护不能将制动限速再次抬高；执行真实位置流。"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf8').split('int main(void)')[0]
s=s.replace('"../app/','"').replace('"../drivers/board/','"').replace('"../drivers/motor/','"'+str(ROOT/'firmware/drivers/motor').replace('\\','/')+'/').replace('"../drivers/hmi_uart/','"'+str(ROOT/'firmware/drivers/hmi_uart').replace('\\','/')+'/')
s+=r'''
static void exercise(unsigned elapsed,unsigned total,int sign,int clipped,int terminal){
 memset(actual,0,sizeof(actual));assert(chassis_stream_begin());
 double dt=fmin(NAV_HEADING_CONTROL_PERIOD_MS,total-elapsed);
 double step=sign*dt/200*CAR_Y_PULSES_PER_MM;
 double seed[4]={step,step,step,step};
 wheel_preview_begin(&stream_wheel_preview,seed,(float)dt);
 stream_wheel_preview.clipped=clipped?15:0;stream_wheel_preview_valid=1;
 for(unsigned i=0;i<4;i++){
  unsigned addr=stream_address[i]-1;
  /* 未截断时设置实测位置超前，走真实目标/实际方向冲突分支。 */
  actual[addr]=(int32_t)round((clipped?-100:100)*sign*stream_sign[i]*65536.0/3200);
  ++sequence[addr];
 }
 chassis_stream_output(0,sign,0,elapsed,total,0,0,0);
 unsigned base=(unsigned)fmax(1,ceil(fabs(step)*60000/dt/3200));
 for(unsigned i=0;i<4;i++){
  unsigned addr=stream_address[i]-1;
  assert(fabs(stream_travel[i]-step)<.00001);
  assert(target[addr]==(int32_t)round(stream_sign[i]*step));
  if(terminal)assert(commanded_speed[addr]<=base);
  else assert(commanded_speed[addr]>base);
 }
}
int main(void){
 for(int direction=-1;direction<=1;direction+=2)for(int clipped=0;clipped<2;clipped++){
  exercise(100,1000,direction,clipped,0);
  exercise(850,1000,direction,clipped,1);
  exercise(975,1000,direction,clipped,1);
  exercise(997,1000,direction,clipped,1);
 }
 puts("PASS: terminal speed cap, nonterminal preview retained, both directions, clipped/conflicting feedback, fractional tail targets unchanged");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(s,encoding='utf8')
 for tick in (20,25):
  subprocess.run(['gcc','-std=c99','-Wall','-Werror','-Wno-unused-function','-Wno-sign-compare',f'-DNAV_HEADING_CONTROL_PERIOD_MS={tick}','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
  subprocess.run([str(p/'test.exe')],check=True)

