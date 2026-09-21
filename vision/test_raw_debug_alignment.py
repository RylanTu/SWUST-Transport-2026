"""Run the firmware alignment loop with scripted vision replies."""
from pathlib import Path
import subprocess
import tempfile
import unittest


class RawAlignmentTests(unittest.TestCase):
    def test_convergence_limits_timeouts_validation_and_pause_handshake(self):
        root=Path(__file__).resolve().parents[1]
        program=r'''
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <assert.h>
#include <math.h>
#define SERIAL_MSG_POSITION 'P'
#define SERIAL_MSG_ERROR 'E'
#define SERIAL_MSG_STATUS 'S'
uint8_t Serial_RxPacket[15];
static const char **samples;
static int sample_count,index_sample,pending,mode,pause_ok,pauses,moves,stops;
static float last_x,last_y;
static const char *state;
void Serial_ClearRxPacket(void){memset(Serial_RxPacket,0,15);}
void Serial_SendByte(uint8_t byte){assert(byte=='2'||byte=='g');pending=byte;if(byte=='g')pauses++;}
int Serial_GetRxMessage(uint8_t kind){
 if(pending=='g'&&kind=='S'){
  if(mode==3)return 0;
  memcpy(Serial_RxPacket,pause_ok?"RAW PAUSED":"ready",pause_ok?10:5);pending=0;return 1;
 }
 if(pending=='2'){
  if(mode==1)return 0;
  if(mode==2&&kind=='E'){pending=0;return 1;}
  if(mode==2)return 0;
  if(kind=='P'){
   assert(index_sample<sample_count);
   memcpy(Serial_RxPacket,samples[index_sample],strlen(samples[index_sample]));index_sample++;pending=0;return 1;
  }
 }
 return 0;
}
void delay_ms1(int ms){assert(ms>=0);}
void car_move(int x,int y,int r){assert(!x&&!y&&!r);stops++;}
void hmi_show_vision_state(const char*s){state=s;}
int raw_position_failed(void){return !memcmp(Serial_RxPacket,"000000004",9);}
void nav_camera_adjust(float x,float y,int speed){assert(speed==25);assert(isfinite(x)&&isfinite(y));last_x=x;last_y=y;moves++;}
'''+'#include "'+(root/'firmware/app/raw_grab_config.h').as_posix()+'"\n'+'#include "'+(root/'firmware/app/raw_debug_alignment.h').as_posix()+'"\n'+r'''
static void reset(const char **a,int n){samples=a;sample_count=n;index_sample=pending=mode=pauses=moves=stops=0;pause_ok=1;last_x=last_y=0;state="";}
int main(void){
 const char *a[]={"037001404","034001404","034001404"};
 reset(a,3);assert(raw_debug_align_and_pause());assert(moves==1&&last_x==20&&last_y==0&&pauses==1&&index_sample==3);
 const char *b[]={"034001401","033601481","034001401","034001401"};
 reset(b,4);assert(raw_debug_align_and_pause());assert(moves==1&&fabsf(last_x-(336-RAW_IMAGE_CENTER_U)*RAW_ALIGN_XX_MM_PER_PX)<.001f&&fabsf(last_y-12.2608f)<.001f&&index_sample==4);
 const char *c[]={"050003501","050003501"};
 reset(c,2);assert(!raw_debug_align_and_pause());assert(moves==1&&pauses==0&&!strcmp(state,"RAW ALIGN RANGE"));
 reset(a,3);mode=1;assert(!raw_debug_align_and_pause());assert(!moves&&!pauses&&!strcmp(state,"RAW ALIGN VIS"));
 reset(a,3);mode=2;assert(!raw_debug_align_and_pause());assert(!moves&&!pauses);
 const char *bad[]={"000000004"};
 reset(bad,1);assert(!raw_debug_align_and_pause());assert(!moves&&!pauses);
 const char *outside[]={"064001651"};
 reset(outside,1);assert(!raw_debug_align_and_pause());assert(!moves&&!pauses);
 const char *malformed[]={"03x501651"};
 reset(malformed,1);assert(!raw_debug_align_and_pause());assert(!moves&&!pauses);
 const char *wrong_color[]={"036501650"};
 reset(wrong_color,1);assert(!raw_debug_align_and_pause());assert(!moves&&!pauses);
 const char *aligned[]={"034001401","034001401"};
 reset(aligned,2);pause_ok=0;assert(!raw_debug_align_and_pause());assert(!moves&&pauses==1&&!strcmp(state,"RAW PAUSE ERR"));
 reset(aligned,2);mode=3;assert(!raw_debug_align_and_pause());assert(!moves&&pauses==1&&!strcmp(state,"RAW PAUSE ERR"));
 const char *stuck[]={"034401401","034401401","034401401","034401401","034401401","034401401","034401401","034401401"};
 reset(stuck,8);assert(!raw_debug_align_and_pause());assert(moves==8&&!pauses&&!strcmp(state,"RAW ALIGN LIMIT"));
 return 0;
}
'''
        # Exercise optional positive limits and the production unlimited default.
        program=program.replace('#include "'+(root/'firmware/app/raw_debug_alignment.h').as_posix()+'"', 'static float step_limit=20;\n#undef RAW_ALIGN_MAX_ROUNDS\n#define RAW_ALIGN_MAX_ROUNDS 8\n#undef RAW_ALIGN_MAX_STEP_MM\n#define RAW_ALIGN_MAX_STEP_MM step_limit\nstatic float distance_limit=60;\n#undef RAW_ALIGN_MAX_TOTAL_MM\n#define RAW_ALIGN_MAX_TOTAL_MM distance_limit\n#include "'+(root/'firmware/app/raw_debug_alignment.h').as_posix()+'"')
        # Append only to main, leaving mock receive functions unchanged.
        insertion=' const char *unlimited[]={"050003501","050003501","050003501","034201401","034201401"};\n distance_limit=0;reset(unlimited,5);assert(raw_debug_align_and_pause());assert(moves==3&&pauses==1&&index_sample==5);\n'
        insertion+=' step_limit=0; distance_limit=0; reset(a,3); assert(raw_debug_align_and_pause()); assert(moves==1 && fabsf(last_x-(370-RAW_IMAGE_CENTER_U)*RAW_ALIGN_XX_MM_PER_PX)<.001f);\n'
        insertion+=' const char *step60[]={"050003501","034201401","034201401"}; step_limit=60; distance_limit=0; reset(step60,3); assert(raw_debug_align_and_pause()); assert(moves==1 && last_x==60 && last_y==60);\n'
        insertion+=' const char *step10[]={"050003501","034201401","034201401"}; step_limit=10; distance_limit=0; reset(step10,3); assert(raw_debug_align_and_pause()); assert(moves==1 && last_x==10 && last_y==10);\n'
        end=program.rfind(' return 0;')
        program=program[:end]+insertion+program[end:]
        with tempfile.TemporaryDirectory() as folder:
            code=Path(folder)/'align.c';binary=Path(folder)/'align.exe'
            code.write_text(program,encoding='utf-8')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)


if __name__=='__main__':
    unittest.main()
