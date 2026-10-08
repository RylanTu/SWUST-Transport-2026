from pathlib import Path
import subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
pwm=(ROOT/'firmware/drivers/board/PWM.c').read_bytes().decode('latin1')
a=pwm.index('uint32_t pwm_sample_millis(void)');b=pwm.index('int yuantai_motion_done(void)',a)
clock=pwm[a:b]
imu=(ROOT/'firmware/drivers/imu/imu.c').read_bytes().decode('latin1')
a=imu.index('void imu_yaw_sample(');b=imu.index('static volatile char',a)
snapshot=imu[a:b]
harness=r"""
#include <stdint.h>
#include <assert.h>
#define TIM2 0
#define TIM_FLAG_Update 0
#define RESET 0
static uint32_t pwm_elapsed_ms,mask,counter,pending;
static uint32_t angle_sequence,angle_received_ms;
static float received_yaw;
static uint32_t __get_PRIMASK(void) {return mask;}
static void __disable_irq(void) {mask=1;}
static void __set_PRIMASK(uint32_t value) {mask=value;}
static uint32_t TIM_GetCounter(int t) {assert(mask==1);return counter;}
static int TIM_GetFlagStatus(int t,int f) {assert(mask==1);return pending;}
"""
suite=r"""
int main(void) {
 pwm_elapsed_ms=100;counter=19000;
 assert(pwm_sample_millis()==119 && mask==0);
 pending=1;counter=1000;
 assert(pwm_sample_millis()==121 && mask==0);
 /* Timer ISR publishes the same time without a discontinuity. */
 pwm_elapsed_ms=120;pending=0;
 assert(pwm_sample_millis()==121);
 mask=1;assert(pwm_sample_millis()==121 && mask==1);
 received_yaw=7.5f;angle_sequence=3;angle_received_ms=121;
 float yaw;uint32_t seq,stamp;
 imu_yaw_sample(&yaw,&seq,&stamp);
 assert(yaw==7.5f && seq==3 && stamp==121 && mask==1);
 mask=0;imu_yaw_sample(&yaw,&seq,&stamp);assert(mask==0);
 return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
 c=Path(d)/'clock.c';exe=Path(d)/'clock.exe'
 c.write_text(harness+clock+snapshot+suite)
 subprocess.run(['gcc',str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('IMU clock: millisecond resolution, pending overflow, atomic sample and IRQ mask restoration passed')
