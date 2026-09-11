"""Compile actual controller and decoder against a deterministic motor plant."""
from pathlib import Path
import subprocess
import tempfile

base=Path(__file__).resolve().parents[1]/'yyb_stm32'
main=(base/'USER/main.c').read_text(encoding='utf-8')
can=(base/'can_ZDT/can.c').read_bytes().decode('latin1')
header=(base/'can_ZDT/can.h').read_bytes().decode('latin1')
struct=header[header.index('typedef struct {'):header.index('} ChassisFeedback;')+len('} ChassisFeedback;')]
controller=main[main.index('#define NAV_IMU_POLL_MS'):main.index('static void nav_camera_adjust')]
decoder=can[can.index('static void chassis_receive('):can.index('/* CHASSIS_RX_TEST_END */')]
prefix=r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>
#define TIM4 4
#define USART2 2
#define USART_IT_RXNE 1
#define DISABLE 0
#define ENABLE 1
#define S_CPOS 10
#define S_FLAG 13
#define CAN_Id_Extended 4
#define CAN_RTR_Data 0
typedef struct {uint32_t ExtId;uint8_t IDE,RTR,DLC,Data[8];} CanRxMsg;
static ChassisFeedback chassis_feedback[4];
static uint32_t chassis_ms;
static uint32_t ChassisMillis(void){return chassis_ms;}
static struct {float integral,error,lastError,output;} mypid;
static int match_stats,mode,vx_cmd,vy_cmd,turn_cmd,corrections,disturbed;
static float yaw;
static double pos[4];
static const char *failure;
static jmp_buf stopped;
static void TIM_Cmd(int a,int b){(void)a;(void)b;}
static void USART_ITConfig(int a,int b,int c){(void)a;(void)b;(void)c;}
static void change_A(int a){(void)a;}
static void hmi_set_text(const char*a,const char*b){(void)a;(void)b;}
static void car_move(int x,int y,int w){vx_cmd=x;vy_cmd=y;turn_cmd=w;if((x||y)&&w)++corrections;}
static void safe_stop(const int*s,const char*r){(void)s;car_move(0,0,0);failure=r;longjmp(stopped,1);}
static void delay_ms1(int ms){
    int i;
    double speed[4]={vx_cmd-vy_cmd-turn_cmd,vx_cmd+vy_cmd-turn_cmd,
                    -vx_cmd+vy_cmd-turn_cmd,-vx_cmd-vy_cmd-turn_cmd};
    if(mode!=2)for(i=0;i<4;++i)pos[i]+=(mode==6?-1:1)*speed[i]*65536.0*ms/60000;
    yaw+=turn_cmd*0.002f*ms;
    if(mode==1&&chassis_ms>500&&!disturbed){yaw+=8;disturbed=1;}
    while(yaw>180)yaw-=360;
    while(yaw< -180)yaw+=360;
    chassis_ms+=ms;
}
static uint32_t imu_read_yaw(float*v){*v=yaw;return mode==4&&chassis_ms>600?6:chassis_ms/100;}
static void ChassisFeedback_Read(ChassisFeedback out[4]){memcpy(out,chassis_feedback,sizeof(chassis_feedback));}
static void Emm_V5_Read_Sys_Params(uint8_t id,int type){
    ChassisFeedback*f=&chassis_feedback[id-1];
    if(mode==3&&id==2&&chassis_ms>600)return;
    if(type==S_CPOS){f->position=(int64_t)pos[id-1];f->position_ms=chassis_ms;++f->position_seq;}
    else{f->flags=mode==5?5:1;f->flags_ms=chassis_ms;++f->flags_seq;}
}
'''
tests=r'''
#define CHECK(x) do{if(!(x)){printf("FAIL %d failure=%s time=%u\n",__LINE__,failure?failure:"none",chassis_ms);return 1;}}while(0)
static void reset(int m){mode=m;vx_cmd=vy_cmd=turn_cmd=corrections=disturbed=0;yaw=0;chassis_ms=0;failure=0;nav_yaw_zero=0;memset(chassis_feedback,0,sizeof(chassis_feedback));memset(pos,0,sizeof(pos));}
static int drive(float x,float y,int m){
    ChassisFeedback zero[4]={{0}},actual[4];float dx,dy;int i;
    reset(m);if(!setjmp(stopped))nav_drive(x,y,0,120);
    if(failure){printf("drive %f %f: %s\n",x,y,failure);return 0;}
    for(i=0;i<4;++i)actual[i].position=(int64_t)pos[i];
    nav_encoder_delta(zero,actual,&dx,&dy);
    return fabsf(dx-x)<3&&fabsf(dy-y)<3&&fabsf(yaw)<=1&&!vx_cmd&&!vy_cmd&&!turn_cmd;
}
int main(void){
    CanRxMsg f={0};ChassisFeedback old[4]={{0}},now[4]={{0}};float dx,dy;
    reset(0);f.ExtId=0x100;f.IDE=4;f.DLC=7;f.Data[0]=0x36;f.Data[1]=1;f.Data[3]=1;f.Data[6]=0x6B;
    chassis_receive(&f);CHECK(chassis_feedback[0].position==-65536);
    f.Data[1]=2;chassis_receive(&f);CHECK(chassis_feedback[0].position_seq==1);
    f.Data[1]=0;f.ExtId=0x500;chassis_receive(&f);CHECK(chassis_feedback[0].position_seq==1);
    f.ExtId=0x101;chassis_receive(&f);CHECK(chassis_feedback[0].position_seq==1);
    f.ExtId=0x100;f.DLC=3;f.Data[0]=0x3A;f.Data[1]=5;f.Data[2]=0x6B;
    chassis_receive(&f);CHECK(chassis_feedback[0].flags==5);
    now[0].position=now[1].position=now[2].position=now[3].position=-65536;
    nav_encoder_delta(old,now,&dx,&dy);CHECK(fabsf(dx)<0.001f&&fabsf(dy)<0.001f);
    CHECK(drive(925,0,0));CHECK(drive(-925,0,0));CHECK(drive(0,925,0));CHECK(drive(0,-925,0));
    CHECK(drive(125,0,1));CHECK(corrections>0&&disturbed);
    reset(2);if(!setjmp(stopped))nav_drive(500,0,0,120);CHECK(failure&&!strcmp(failure,"NO PROGRESS")&&!vx_cmd);
    reset(3);if(!setjmp(stopped))nav_drive(925,0,0,120);CHECK(failure&&!strcmp(failure,"ENCODER LOST")&&!vx_cmd);
    reset(4);if(!setjmp(stopped))nav_drive(925,0,0,120);CHECK(failure&&!strcmp(failure,"IMU NO DATA")&&!vx_cmd);
    reset(5);if(!setjmp(stopped))nav_drive(925,0,0,120);CHECK(failure&&!strcmp(failure,"MOTOR FAULT")&&!vx_cmd);
    reset(6);if(!setjmp(stopped))nav_drive(925,0,0,120);CHECK(failure&&!strcmp(failure,"ENCODER SIGN")&&!vx_cmd);
    reset(0);if(!setjmp(stopped))nav_turn(90);CHECK(!failure);
    puts("PASS: CAN decoder, odometry, four directions, moving yaw correction, feedback faults");return 0;
}
'''
with tempfile.TemporaryDirectory(prefix='moving-heading-') as d:
    p=Path(d);(p/'test.c').write_text('#include <stdint.h>\n'+struct+prefix+decoder+controller+tests,encoding='utf-8')
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-O2',str(p/'test.c'),'-o',str(p/'test.exe')],check=True)
    subprocess.run([str(p/'test.exe')],check=True,timeout=15)
