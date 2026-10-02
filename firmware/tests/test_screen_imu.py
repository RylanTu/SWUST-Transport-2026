"""Execute the real parked IMU helper with simulated SDK replies and clock."""
from pathlib import Path
import subprocess
import tempfile
import unittest

class ScreenImuTests(unittest.TestCase):
    def test_actual_uart_parser_accepts_only_valid_parked_imu_packets(self):
        root=Path(__file__).resolve().parents[1]
        source=(root/'drivers/vision_uart/uart6_ckp.c').read_text(encoding='utf-8')
        constants=source[source.index('#define HMI_CONFIG_HEAD'):source.index('/**************************************************************************')]
        parser=source[source.index('uint8_t HMI_TakeRoutePacket'):source.index('/* ROUTE_RX_TEST_END */')]
        program=r'''
#include <assert.h>
#include <stdint.h>
typedef struct { uint8_t kind; uint16_t sequence,token; uint8_t start_zone; uint32_t obstacle_mask; } HMI_RoutePacket;
static uint32_t __get_PRIMASK(void){return 0;}
static void __disable_irq(void){}
static void __set_PRIMASK(uint32_t n){(void)n;}
''' + constants + parser + r'''
static void send(unsigned token,int corrupt,int mask){
 uint8_t p[14]={0xa7,4,6,0x34,0x12,0,0,1,0,0,0,0,0,0x7a};unsigned i;
 p[5]=(uint8_t)token;p[8]=(uint8_t)mask;
 for(i=0;i<12;i++){p[12]^=p[i];}
 p[12]^=(uint8_t)corrupt;
 for(i=0;i<14;i++)HMI_ProcessRxByte(p[i]);
}
int main(void){HMI_RoutePacket p;unsigned i;
 for(i=1;i<=3;i++){send(i,0,0);assert(HMI_TakeRoutePacket(&p));assert(p.kind==6&&p.token==i&&p.sequence==0x1234);}
 send(4,0,0);assert(!HMI_TakeRoutePacket(&p));
 send(1,1,0);assert(!HMI_TakeRoutePacket(&p));
 send(1,0,1);assert(!HMI_TakeRoutePacket(&p));
 HMI_LockRouteConfig();send(1,0,0);assert(!HMI_TakeRoutePacket(&p));
 HMI_UnlockRouteConfig();send(3,0,0);assert(HMI_TakeRoutePacket(&p));return 0;}
'''
        with tempfile.TemporaryDirectory() as folder:
            code=Path(folder)/'parser.c';binary=Path(folder)/'parser.exe'
            code.write_text(program,encoding='utf-8')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

    def test_hold_calibrate_deduplicate_exit_and_failure(self):
        source = (Path(__file__).resolve().parents[1] / 'app/robot_startup.c').read_text(encoding='utf-8')
        implementation = source.split('/* SCREEN_IMU_IMPL_BEGIN */')[1].split('/* SCREEN_IMU_IMPL_END */')[0]
        program = r'''
#include <assert.h>
#include <stdint.h>
typedef struct { uint8_t kind; uint16_t sequence,token; } HMI_RoutePacket;
static int clock_ms,starts,saves,stop_calls,fail;
#define WIT_HAL_OK 0
static void hmi_set_text(const char *a,const char *b){(void)a;(void)b;}
static void Serial_SendString(const char *s){(void)s;}
static void delay_ms1(int ms){clock_ms+=ms;}
static void car_move(int a,int b,int c){assert(!a&&!b&&!c);stop_calls++;}
static int WitStartAccCali(void){starts++;return fail;}
static int WitStopAccCali(void){saves++;return fail;}
''' + implementation + r'''
int main(void){
 HMI_RoutePacket p={6,1,3};
 assert(screen_imu_handle(&p));assert(screen_imu_hold&&stop_calls==1);
 assert(starts==0&&saves==0&&clock_ms==0);
 p.sequence=2;p.token=1;assert(screen_imu_handle(&p));
 assert(starts==1&&saves==1&&clock_ms==12000&&screen_imu_hold);
 screen_imu_handle(&p);assert(starts==1&&clock_ms==12000);
 p.token=2;screen_imu_handle(&p);assert(!screen_imu_hold);
 p.sequence=3;p.token=1;fail=1;screen_imu_handle(&p);
 assert(screen_imu_hold&&starts==2&&saves==1);
 p.token=2;screen_imu_handle(&p);assert(!screen_imu_hold);
 p.kind=5;assert(!screen_imu_handle(&p));assert(!screen_imu_hold);
 return 0;
}
'''
        with tempfile.TemporaryDirectory() as folder:
            code=Path(folder)/'imu.c';binary=Path(folder)/'imu.exe'
            code.write_text(program,encoding='utf-8')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(code),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

if __name__ == '__main__': unittest.main()
