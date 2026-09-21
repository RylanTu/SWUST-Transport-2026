"""Execute the actual STM32 calibration loop with mocked hardware."""
from pathlib import Path
import subprocess
import tempfile
import unittest

class MechanicalCalibrationTests(unittest.TestCase):
    def test_limits_deduplication_pose_and_completed_action_reply(self):
        header = Path(__file__).resolve().parents[1]/'firmware/app/vision_mechanical_calibration.h'
        program = r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <setjmp.h>
#include <math.h>
#include <stdlib.h>
uint8_t Serial_RxPacket[15],Serial_TxPacket[15];
static jmp_buf exit_loop;
static int index_request, index_reply, moves, closes, opens, poses, waited, push_moves, push_pulses;
static float x_total,y_total,yaw_command;
static int lift_target,lift_moves;
static const char *requests[]={
 "00Q+000","01X+010","01X+010","01X+020","02X+020","03X+020",
 "04X+020","05Y-010","06C+000","07P+000","08R+186","09R+185",
 "10C+000","11O+000","12X+010","13X+001","14X*010","15Q+001",
 "16F+005","17B+000","18F+005","18F+005","19F+006","20F+005",
 "21F+005","22F+005","23F+005","24F+005","25B+000","26F+005",
 "27F-005","28P+000","29F+005","30F+001",
 "31L+080","32F+005","33F+005","34F+005","35F+005","36F+005",
 "37F+005","38F+005","39F+005","40F+005","41F+005","42F+005",
 "43F+005","44L+025","45F-005","46L+080","47B+000","48F+005",
 "49F+001","50L+081",
 "51F-005","52F-005","53F-005","54F-005","55F-005","56F-005","57F-005","58F-005","59F-005","60F-005","61F-005","62F-005","63F-005","64F-005","65F-005","66F-005","67F-005","68F-005","69F-005","70F-005","71F-005","72F-005","73F-005","74F-005","75F-005","76F-005","77F-005","78F-005","79F-005","80F-005","81F-005","82F-005","83F-001","84L+025","85B+000","86F-001","87D+050","88D+010","89D+020","90D+030","91D+040","92D+050","93D+060","94D+000","95C+000","96D+040"};
static const char *responses[]={
 "00CAL PUSH V4","01DONE","01DONE","01SEQ ERR","02DONE","03DONE",
 "04RANGE","05DONE","06RANGE","07DONE","08RANGE","09DONE",
 "10DONE","11DONE","12DONE","13RANGE","14FORMAT","15RANGE",
 "16RANGE","17DONE","18DONE","18DONE","19RANGE","20DONE",
 "21DONE","22DONE","23DONE","24RANGE","25DONE","26RANGE",
 "27DONE","28RANGE","29DONE","30RANGE",
 "31DONE","32DONE","33DONE","34DONE","35DONE","36DONE",
 "37DONE","38DONE","39DONE","40DONE","41DONE","42DONE",
 "43RANGE","44RANGE","45DONE","46DONE","47DONE","48DONE",
 "49RANGE","50RANGE",
 "51DONE","52DONE","53DONE","54DONE","55DONE","56DONE","57DONE","58DONE","59DONE","60DONE","61DONE","62DONE","63DONE","64DONE","65DONE","66DONE","67DONE","68DONE","69DONE","70DONE","71DONE","72DONE","73DONE","74DONE","75DONE","76DONE","77DONE","78DONE","79DONE","80DONE","81DONE","82DONE","83RANGE","84RANGE","85DONE","86RANGE","87RANGE","88DONE","89DONE","90DONE","91DONE","92DONE","93RANGE","94RANGE","95DONE","96DONE"};
void car_move(int x,int y,int r){assert(x==0 && y==0 && r==0);}
void hmi_show_vision_state(const char*s){(void)s;}
void WHT101_ANGLEZCali(void){}
void delay_ms1(int ms){waited+=ms;}
void Serial_ClearRxPacket(void){}
int Serial_GetRxMessage(uint8_t type){
 assert(type=='G');
 if(index_request==(int)(sizeof(requests)/sizeof(requests[0]))) longjmp(exit_loop,1);
 memset(Serial_RxPacket,0,15);
 memcpy(Serial_RxPacket,requests[index_request],strlen(requests[index_request]));
 index_request++;return 1;
}
void Serial_SetTxType(uint8_t type){assert(type=='G');}
void Serial_SendPacket(void){
 assert(strcmp((char*)Serial_TxPacket,responses[index_reply])==0);
 if(index_reply==9) assert(waited>=4500); /* startup + full pose + settle */
 index_reply++;
}
void PID_car_move_distance(float x,float y,int heading,int speed){
 assert(heading==0 && speed==25); moves++;x_total+=x;y_total+=y;
}
void set_zhuashou_kai(void){opens++;}
int move_all1(float p,int s,int a,int z,int s1,int a1,float r,int rs){
 (void)p;(void)s;(void)a;(void)z;(void)s1;(void)a1;(void)rs;
 assert(fabsf(r-187.9f)<0.001f);poses++;return 3000;
}
void set_yuantai_Angle(float r,int duration){assert(duration==1000);yaw_command=r;}
double shengjiang_control(int target,int speed,int acceleration){
 assert(speed==300 && acceleration==100 && abs(target-lift_target)<=10);
 lift_target=target;lift_moves++;return 500;
}
void grip_close_and_wait(void){closes++;}
void Emm_V5_Pos_Control(int motor,int direction,int speed,int acceleration,uint32_t pulses,int absolute,int sync){
 assert(motor==6 && speed==300 && acceleration==100 && !absolute && !sync);
 push_moves++;push_pulses+=direction?-(int)pulses:(int)pulses;
}
double shengjiang_move_delay(float pulses,int acceleration,int speed){
 assert(pulses==127 && acceleration==100 && speed==300);return 500;
}
''' + '#include "'+header.as_posix()+'"\n' + r'''
int main(void){
 if(setjmp(exit_loop)==0) vision_mechanical_calibration_run();
 assert(index_reply==100 && moves==5);
 assert(x_total==60 && y_total==-10);
 assert(poses==1 && closes==2 && opens==2);
 assert(fabsf(yaw_command-187.9f)<0.001f);
 assert(push_moves==52 && push_pulses==-2032);
 assert(lift_moves==6 && lift_target==40);
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as folder:
            code=Path(folder)/'test.c';binary=Path(folder)/'test.exe'
            code.write_text(program,encoding='utf-8')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)


    def test_fixed_raw_debug_pose_push_grab_and_no_chassis_motion(self):
        self.run_raw_loop(False)

    def test_failed_alignment_keeps_query_alive_and_requires_manual_unlock(self):
        self.run_raw_loop(True)

    def run_raw_loop(self, failed):
        root=Path(__file__).resolve().parents[1]
        program=r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <setjmp.h>
#include <stdlib.h>
uint8_t Serial_RxPacket[15],Serial_TxPacket[15];
static jmp_buf done;
static int index_request,index_reply,poses,opens,closes,push_moves,push_pulses,lift_moves,lift_target,alignments;
static const char *requests[]={"00Q+000","01X+010","02Y+010","03U+120","03U+120","04U+120","05T+000","06U+040","07T+000","08D+040","09D+030","10D+020","11D+010","12D+000","13U+040","14L+025","15U+120","16U+060","17D+011","18T+001"};
static const char *responses[]={"00RAW GRAB V2","01RANGE","02RANGE","03DONE","03DONE","04DONE","05DONE","06RANGE","07RANGE","08DONE","09DONE","10DONE","11DONE","12DONE","13DONE","14DONE","15RANGE","16DONE","17RANGE","18RANGE"};
void car_move(int x,int y,int r){assert(!x&&!y&&!r);}
void hmi_show_vision_state(const char*s){(void)s;}
void WHT101_ANGLEZCali(void){}
void delay_ms1(int ms){assert(ms>=0);}
void Serial_ClearRxPacket(void){}
int Serial_GetRxMessage(uint8_t type){
 assert(type=='G');
 if(index_request==20)longjmp(done,1);
 memset(Serial_RxPacket,0,15);memcpy(Serial_RxPacket,requests[index_request],strlen(requests[index_request]));index_request++;return 1;
}
void Serial_SetTxType(uint8_t type){assert(type=='G');}
void Serial_SendPacket(void){assert(!strcmp((char*)Serial_TxPacket,responses[index_reply]));index_reply++;}
void PID_car_move_distance(float x,float y,int h,int v){(void)x;(void)y;(void)h;(void)v;assert(0);}
void set_zhuashou_kai(void){opens++;}
int move_all1(float p,int s,int a,int z,int s1,int a1,float r,int rs){
 (void)s;(void)a;(void)s1;(void)a1;(void)rs;assert(p==40&&z==0&&r==187.9f);poses++;return 1000;
}
void set_yuantai_Angle(float r,int t){(void)r;(void)t;assert(0);}
void grip_close_and_wait(void){closes++;}
void Emm_V5_Pos_Control(int motor,int dir,int speed,int acceleration,uint32_t pulses,int absolute,int sync){
 assert(motor==6&&speed==300&&acceleration==100&&pulses==127&&!absolute&&!sync);push_moves++;push_pulses+=dir?-(int)pulses:(int)pulses;
}
double shengjiang_move_delay(float p,int a,int s){assert(p==127&&a==100&&s==300);return 500;}
double shengjiang_control(int target,int speed,int acceleration){assert(abs(target-lift_target)<=10&&speed==300&&acceleration==100);lift_target=target;lift_moves++;return 500;}
#define RAW_GRAB_DEBUG_MODE 1
"""+'#include "'+(root/'firmware/app/raw_grab_config.h').as_posix()+'"\n'+'int raw_debug_align_and_pause(void);\n'+'#include "'+(root/'firmware/app/vision_mechanical_calibration.h').as_posix()+'"\n'+r"""
int raw_debug_align_and_pause(void){alignments++;return 1;}
int main(void){if(!setjmp(done))vision_mechanical_calibration_run();assert(alignments==1);assert(index_reply==20&&poses==1&&opens==2&&closes==1);assert(push_moves==36&&push_pulses==508);assert(lift_moves==9&&lift_target==0);return 0;}
"""
        program=program.replace('RAW GRAB V2','RAW GRAB V3')
        program=program.replace('int raw_debug_align_and_pause(void);', 'int raw_debug_align_and_pause(void);\nstatic const char *raw_debug_alignment_error="ALIGN RANGE";\nint raw_debug_pause_vision(void){return 0;}')
        if failed:
            start=program.index('static const char *requests[]=')
            end=program.index('void car_move',start)
            program=program[:start]+r'''
static const char *requests[]={"00Q+000","01A+000","02F+005","03D+010","04U+045","05T+000","06R+180","07C+000","08O+000","09S+000","10I+001","10I+001","11A+000","12F+005","13Q+000","14D+010","15D+000","16U+040","17A+000","18Q+000"};
static const char *responses[]={"00RAW GRAB V3","01ALIGN RANGE","02ALIGN LOCK","03ALIGN LOCK","04ALIGN LOCK","05ALIGN LOCK","06ALIGN LOCK","07ALIGN LOCK","08DONE","09DONE","10DONE","10DONE","11CAL MANUAL","12DONE","13RAW GRAB V3","14DONE","15DONE","16DONE","17CAL MANUAL","18RAW GRAB V3"};
''' + program[end:]
            program=program.replace('alignments++;return 1;', 'alignments++;return 0;')
            program=program.replace('opens==2&&closes==1','opens==2&&closes==0')
            program=program.replace('push_moves==36&&push_pulses==508','push_moves==2&&push_pulses==0')
            program=program.replace('lift_moves==9&&lift_target==0','lift_moves==2&&lift_target==0')
        program=program.replace('RAW GRAB V3','RAW GRAB V4')
        program=program.replace('int raw_debug_align_and_pause(void);','int raw_debug_align_and_pause(void);\nconst char *grip_pwm_readback(int selector){assert(selector>=0&&selector<=2);return "P0500E1M2A1";}')
        if failed:
            program=program.replace('"03D+010"','"03H+000"').replace('"03ALIGN LOCK"','"03P0500E1M2A1"')
        with tempfile.TemporaryDirectory() as folder:
            code=Path(folder)/'raw.c';binary=Path(folder)/'raw.exe'
            code.write_text(program,encoding='utf-8')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

if __name__=='__main__':
    unittest.main()
