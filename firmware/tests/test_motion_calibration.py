"""运行真实校准计划/流程，验证逐段发车、四种转向、反馈故障及模式隔离。"""
from pathlib import Path
import subprocess
import tempfile
from build_profile import profile_flags

ROOT=Path(__file__).resolve().parents[2]
source=r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <setjmp.h>
#include "motion_calibration_plan.h"
#include "motion_status.h"
static unsigned starts,moves,fault,done,begins,ends;
static unsigned line_moves,curve_moves;
static int match_stats,cal_direction,cancel_exit;
static float entry_adjust,exit_adjust,fake_yaw;
static jmp_buf stopped;
static char final_stage[96];
static int32_t positions[4];
static uint32_t pwm_sample_millis(void){return moves*3000+starts*100;}
static void PID_test_log(const char *format,...){
 char text[400];va_list args;va_start(args,format);
 int n=vsnprintf(text,sizeof(text),format,args);va_end(args);assert(n>0 && n<(int)sizeof(text));
 if(strstr(text,"~MCALBEGIN:"))begins++;
 if(strstr(text,"~MCALEND:"))ends++;
 if(strstr(text,"~MCALDONE:"))done++;
 if(strstr(text,"~MCALCFG:R"))assert(strstr(text,":COMP0:") && strstr(text,":MEASURED_SCALE1:"));
}
static void hmi_set_text(const char *name,const char *value){
 if(!strcmp(name,"t1"))snprintf(final_stage,sizeof(final_stage),"%s",value);
}
static void distance_test_screen_start(const char *stage,const char *yaw,const char *encoder){
 assert(starts==moves);assert(strstr(stage,"CAL"));assert(yaw[0] && encoder[0]);
 if(starts)assert(strstr(encoder,"LAST"));
 starts++;
}
static int distance_test_yaw(float *yaw){
 *yaw=fake_yaw;return !(fault==1 || (fault==4 && moves));
}
static int distance_test_wheels(int32_t *out){
 memcpy(out,positions,sizeof(positions));return !(fault==2 || (fault==5 && moves));
}
uint32_t chassis_position_timed_snapshot(uint8_t addr,int32_t *out,uint32_t *stamp){
 assert(addr>=1 && addr<=4);*out=positions[addr-1];*stamp=pwm_sample_millis();return starts+moves+1;
}
static void safe_stop(const void *stats,const char *reason){
 (void)stats;assert(strstr(reason,"CAL"));longjmp(stopped,1);
}
static void PID_set_overlap_work(void (*work)(void)){assert(!work);}
static void PID_set_arrival_work(void (*work)(void),uint32_t ms){assert(!work && !ms);}
static void PID_set_scan_vertex(unsigned v){assert(!v);}
static void PID_set_path_calibration_direction(int d){cal_direction=d;}
static void PID_set_path_cancel_forward_right_exit(unsigned c){cancel_exit=c;}
static void PID_set_path_distance_adjustment(float e,float x){entry_adjust=e;exit_adjust=x;}
static void check_entry(void){
 assert(starts==moves+1 && !cancel_exit && entry_adjust==0 && exit_adjust==0);
}
static void PID_car_move_distance(float f,float l,float yaw,float speed){
 MotionCalibrationStep step;assert(motion_calibration_step(moves,&step));
 check_entry();assert(!step.curve && f==step.forward_mm && l==step.lateral_mm);
 assert(yaw==fake_yaw && speed==MOTION_CALIBRATION_SPEED);
 moves++;line_moves++;
}
static uint8_t PID_car_move_path_facing_with_corner(const RoutePathPoint *p,unsigned count,
 float radius,float yaw,float speed,unsigned slow,int drive,void (*work)(void),void (*arrival)(void)){
 MotionCalibrationStep step;RoutePathProfile path;float expected_f,expected_l;
 RoutePathPoint expected[3];assert(motion_calibration_step(moves,&step));check_entry();
 assert(step.curve && drive==step.drive && cal_direction==drive && count==3 && !slow && !work && !arrival);
 assert(radius==NAV_CURVE_RADIUS_MM && speed==MOTION_CALIBRATION_SPEED && yaw==fake_yaw);
 assert(motion_calibration_curve(&step,yaw,expected,&expected_f,&expected_l));
 for(unsigned i=0;i<3;i++)assert(fabs(p[i].x-expected[i].x)<.001 && fabs(p[i].y-expected[i].y)<.001);
 assert(route_path_build(&path,p,3,radius));
 route_path_upgrade_motion_adjusted(&path,drive,0,NAV_CURVE_DISTANCE_COMP_ENABLED,0,0,0);
 assert(path.parts[1].smooth);
 fake_yaw-=step.turn*90;while(fake_yaw>180)fake_yaw-=360;while(fake_yaw< -180)fake_yaw+=360;
 moves++;curve_moves++;return fault!=3;
}
unsigned PID_motion_error(void){return fault==3 ? MOTION_POSITION_TIMEOUT:0;}
unsigned PID_motion_feedback_degraded(void){return 0;}
void PID_motion_diagnostics(void){}
#include "motion_calibration_runtime.h"
static void reset(unsigned failure){
 starts=moves=done=begins=ends=line_moves=curve_moves=0;fault=failure;fake_yaw=37;
 final_stage[0]=0;cal_direction=99;cancel_exit=1;entry_adjust=exit_adjust=123;
}
/* EXPECTED_CASES */
int main(void){
 assert(MOTION_CALIBRATION_MODE && !BASIC_MOTION_ONLY && !NAV_DISTANCE_TEST_MODE);
 assert(!FLOW_RAW_STRAIGHT_TEST && !FLOW_AXIS_AUTO_TEST && !FLOW_TEST_MODE);
 assert(!NAV_CURVE_DEBUG_MODE && !NAV_MOTION_STATION_VISION && !PLACEMENT_CALIBRATION_MODE);
 assert(NAV_WHEEL_TRACE_ENABLED && NAV_OPTICAL_FLOW_MODE==1 && FLOW_RAW_CAPTURE_MODE);
 assert(!START_PROJECTION_ACTIVE);
 assert(!NAV_CURVE_DISTANCE_COMP_ENABLED);
 /* 已确认的直线实测比例必须保留，不能把“关弯道补偿”变成取消横移标定。 */
 assert(fabs(CAR_Y_PULSES_PER_MM-10.27631431)<.00001);
 assert(fabs(CAR_X_PULSES_PER_MM-11.23963184)<.00001);
 unsigned count=motion_calibration_count(),expected_lines=0,expected_curves=0;
 assert(count==sizeof(expected_cases)/sizeof(expected_cases[0]));
 MotionCalibrationStep step;
 for(unsigned n=0;n<count;n++){
  const ExpectedCase *expected=&expected_cases[n];
  assert(motion_calibration_step(n,&step));assert(step.id==n+1);
  assert(step.case_id==expected->case_id && step.repeat==expected->repeat);
  assert(step.curve==expected->curve && step.direction==expected->direction);
  assert(step.drive==expected->drive);
  assert(fabs(step.forward_mm-expected->forward)<.001 && fabs(step.lateral_mm-expected->lateral)<.001);
  if(step.curve)assert(step.turn==expected->turn);
  if(step.curve){
   /* 独立检查物理前进/后退及车头左右转，不把负电机坐标当成前进。 */
   float leg=MOTION_CALIBRATION_CURVE_STRAIGHT_MM+route_smooth_extent(150);
   for(int yaw=-179;yaw<=179;yaw+=37){
    RoutePathPoint points[3];float f,l;
    assert(motion_calibration_curve(&step,(float)yaw,points,&f,&l));
    assert(fabs(f-step.drive*leg)<.01);
    assert(fabs(l-step.drive*step.turn*leg)<.01);
   }
   expected_curves++;
  }else{
   assert((step.forward_mm==0)!=(step.lateral_mm==0));
   if(step.direction==1)assert(step.forward_mm>0);
   if(step.direction==2)assert(step.forward_mm<0);
   if(step.direction==3)assert(step.lateral_mm<0);
   if(step.direction==4)assert(step.lateral_mm>0);
   expected_lines++;
  }
 }
 assert(!motion_calibration_step(count,&step));
 assert(!motion_calibration_step(0,0));
 reset(0);if(setjmp(stopped)==0)motion_calibration_run();else assert(0);
 assert(moves==count && starts==count && begins==count && ends==count && done==1);
 assert(line_moves==expected_lines && curve_moves==expected_curves);
 assert(strstr(final_stage,"CAL DONE"));
 for(unsigned failure=1;failure<=5;failure++){
  reset(failure);
  if(setjmp(stopped)==0){motion_calibration_run();assert(0);}
  assert(!done && starts==1 && moves==(failure<=2 ? 0U:1U));
 }
 printf("mode %d item %d: %u steps, selected cases and distances, no curve compensation, measured scale retained, manual starts, five failure cases passed\n",
        MOTION_CALIBRATION_MODE,MOTION_CALIBRATION_ITEM,count);
}
'''
disabled_source=r'''
#include <assert.h>
#include "motion_calibration_plan.h"
int main(void){
 assert(!MOTION_CALIBRATION_MODE && motion_calibration_count()==0);
 assert(NAV_CURVE_DISTANCE_COMP_ENABLED==1);
 assert(fabs(CAR_X_PULSES_PER_MM-11.23963184)<.00001);
 assert(fabs(CAR_Y_PULSES_PER_MM-10.27631431)<.00001);
 MotionCalibrationStep step;
 assert(!motion_calibration_step(0,&step));
 return 0;
}
'''
def expected_cases(mode, item, repeats):
    """用配置说明中的项目表独立检查筛选结果和执行顺序。"""
    # 每行：项目号、直线/转弯、方向号、前后mm、左右mm、前进/后退、车头转向。
    lines=[(1,0,1,1600,0,1,0),(2,0,2,-1600,0,1,0),
           (3,0,3,0,-1600,1,0),(4,0,4,0,1600,1,0)]
    turns=[(1,1,1,0,0,1,1),(2,1,2,0,0,1,-1),
           (3,1,3,0,0,-1,1),(4,1,4,0,0,-1,-1)]
    if mode==1:
        groups=[lines]
    elif mode==2:
        groups=[turns]
    elif mode==3:
        groups=[lines,[(row[0]+4,*row[1:]) for row in turns]]
    else:
        groups=[]
        for offset,distance in [(0,400),(4,800),(8,1600)]:
            groups.append([(offset+1,0,1,distance,0,1,0),(offset+2,0,2,-distance,0,1,0),
                           (offset+3,0,3,0,-distance,1,0),(offset+4,0,4,0,distance,1,0)])
    result=[]
    for group in groups:
        for repeat in range(1,repeats+1):
            for row in group:
                selected=(not item or (mode==1 and item==5 and row[2] in (3,4)) or (mode==4 and item>=13 and row[2]==item-12) or row[0]==item)
                if selected: result.append((row[0],repeat,*row[1:]))
    values=',\n'.join('{'+','.join(map(str,row))+'}' for row in result)
    return ('typedef struct { unsigned case_id,repeat; int curve; unsigned direction; '
            'float forward,lateral; int drive,turn; } ExpectedCase;\n'
            'static const ExpectedCase expected_cases[]={\n'+values+'\n};')

with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as directory:
    folder=Path(directory);c=folder/'calibration.c';exe=folder/'calibration.exe'
    for mode,max_item in [(1,5),(2,4),(3,8),(4,16)]:
        for item in range(max_item+1):
            c.write_text(source.replace('/* EXPECTED_CASES */',expected_cases(mode,item,2)),encoding='utf8')
            flags=profile_flags(folder,MOTION_CALIBRATION_MODE=mode,
                MOTION_CALIBRATION_ITEM=item,
                MOTION_CALIBRATION_REPEATS=2)
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-unused-function',
                '-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),
                *flags,str(c),'-lm','-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)
    c.write_text(disabled_source,encoding='utf8')
    # 独立构造补偿开启的基线，验证关闭标定不会改它；不依赖当前实车默认值。
    flags=profile_flags(folder,MOTION_CALIBRATION_MODE=0,NAV_CURVE_DISTANCE_COMP_ENABLED=1)
    subprocess.run(['gcc','-std=c99','-I'+str(ROOT/'firmware/app'),
        '-I'+str(ROOT/'firmware/drivers/board'),*flags,str(c),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
    print('mode 0: calibration disabled; production scale and turn compensation preserved')
    for mode,item in [(1,6),(2,5),(3,9),(4,17),(1,-1)]:
        flags=profile_flags(folder,MOTION_CALIBRATION_MODE=mode,MOTION_CALIBRATION_ITEM=item)
        result=subprocess.run(['gcc','-std=c99','-I'+str(ROOT/'firmware/app'),
            '-I'+str(ROOT/'firmware/drivers/board'),*flags,'-fsyntax-only',str(c)],capture_output=True)
        assert result.returncode!=0, (mode,item)
    print('invalid mode/item combinations rejected at compile time')
