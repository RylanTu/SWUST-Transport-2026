#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct {float start_angle,target_angle,current_angle;int moving_flag,t,time;void (*SetServoAngle)(float);} Servo_t;
Servo_t yuantai,zhuashou;
typedef int FLASH_Status;
#define FLASH_COMPLETE 0
#define FLASH_FLAG_EOP 1
#define FLASH_FLAG_OPERR 2
#define FLASH_FLAG_WRPERR 4
#define FLASH_FLAG_PGAERR 8
#define FLASH_FLAG_PGPERR 16
#define FLASH_FLAG_PGSERR 32
#define FLASH_Sector_10 10
#define FLASH_Sector_11 11
#define VoltageRange_3 3
static uint32_t bank0[32],bank1[32];
static int words,fail_word=-1,erase_count,move_count,stop_count,zero_count;
static float push_pos,height_pos;
static uint16_t last_rpm;
void FLASH_Unlock(void){}
void FLASH_Lock(void){}
void FLASH_ClearFlag(unsigned f){(void)f;}
FLASH_Status FLASH_EraseSector(unsigned sector,unsigned range) {
 (void)range;memset(sector==10?bank0:bank1,255,sizeof(bank0));words=0;erase_count++;return FLASH_COMPLETE;
}
FLASH_Status FLASH_ProgramWord(uintptr_t addr,uint32_t value) {
 if(words++==fail_word)return 1;*(uint32_t *)addr=value;return FLASH_COMPLETE;
}
void Emm_V5_Stop_Now(unsigned axis,unsigned sync) {(void)axis;(void)sync;stop_count++;}
void Emm_V5_Pos_Control(unsigned axis,unsigned dir,uint16_t rpm,unsigned accel,uint32_t pulses,unsigned absolute,unsigned sync) {
 (void)dir;(void)accel;(void)absolute;(void)sync;assert(axis==5 || axis==6);assert(pulses>0);assert(rpm<=200);last_rpm=rpm;move_count++;
}
void __disable_irq(void){}
void __enable_irq(void){}
void delay_ms1(int ms){(void)ms;}
void set_zhuashou_Angle(float angle,float time){zhuashou.target_angle=angle-1;zhuashou.time=(int)time;}
void grasp_axes_read(float *push,float *height){*push=push_pos;*height=height_pos;}
void grasp_axes_commit(float push,float height){push_pos=push;height_pos=height;}
void grasp_axes_zero(void){push_pos=height_pos=0;zero_count++;}
/* Actual grasp_params.c is inserted here by the Python runner. */
__RUNTIME__
static unsigned seq=0;
static void request(unsigned action,unsigned pos,unsigned step){grasp_request((uint16_t)++seq,(uint16_t)action,(uint8_t)pos,step);}
static void finish(void){unsigned limit=10000;while(grasp.busy && --limit)grasp_tick();assert(limit);}
int main(void) {
 GraspValues v,old;GraspRecord r;unsigned i;int count;
 gp_defaults(&v);assert(gp_valid(&v));old=v;
 {char shown[64];gp_format_value(GP_HOME,&v,shown,sizeof(shown));assert(!strcmp(shown,"GP_D_HOME=549 / 54.9deg"));
  v.value[GP_RETRACT]=-487;gp_format_value(GP_RETRACT,&v,shown,sizeof(shown));assert(!strcmp(shown,"GP_D_RETRACT=-487 / -48.7mm"));v=old;}
 assert(!gp_adjust(&v,GP_LIFT,100));assert(!memcmp(&v,&old,sizeof(v)));
 assert(!gp_adjust(&v,GP_PUSH2,100));assert(!gp_adjust(&v,GP_COUNT,1));
 v.value[GP_RAW]=3400;v.value[GP_OFFSET2]=500;assert(!gp_valid(&v));
 gp_defaults(&v);v.value[GP_CLOSE]=v.value[GP_OPEN]+1;assert(!gp_valid(&v));
 memset(&r,0,sizeof(r));r.magic=0x47525031;r.version=1;r.values=old;r.crc=gp_crc(&r);r.commit=0x434F4D54;assert(gp_record_valid(&r));
 for(i=0;i<sizeof(r);i++){uint8_t *byte=(uint8_t *)&r;byte[i]^=1;assert(!gp_record_valid(&r));byte[i]^=1;}
 assert(gp_record_newer(0,0xFFFFFFFF));assert(!gp_record_newer(0xFFFFFFFF,0));
 memset(bank0,255,sizeof(bank0));memset(bank1,255,sizeof(bank1));grasp_init();assert(!grasp.reference_valid);
 request(1,1,1);request(11,1,1);assert(grasp.state==12 && !grasp.busy && !move_count);
 request(9,1,1);assert(grasp.reference_valid && zero_count==1);
 request(6,1,1);assert(grasp.busy && yuantai.target_angle==54.9f);
 count=grasp.ticks;grasp_request((uint16_t)seq,6,1,1);assert(grasp.ticks==count);finish();
 request(3,1,1);request(5,1,10);assert(grasp.draft.value[GP_RAW]==1759 && grasp.saved.value[GP_RAW]==1749);
 request(7,1,1);assert(grasp.state==4 && grasp.saved.value[GP_RAW]==1759 && erase_count==1);
 count=erase_count;grasp_request((uint16_t)seq,7,1,1);assert(erase_count==count);
 grasp_init();assert(grasp.saved.value[GP_RAW]==1759 && !grasp.reference_valid);
 request(1,2,1);request(9,2,1);request(11,2,1);assert(grasp.busy);count=move_count;
 request(5,2,1);assert(grasp.busy);request(15,2,1);assert(!grasp.busy && !grasp.reference_valid && stop_count==2);
 assert(yuantai.start_angle==yuantai.current_angle && yuantai.t==0);
 for(i=0;i<100;i++)grasp_tick();assert(move_count==count);
 request(11,2,1);assert(grasp.state==12);request(9,2,1);
 count=move_count;grasp_request((uint16_t)(seq-2),11,2,1);assert(!grasp.busy && move_count==count);
 request(11,2,1);finish();
 assert(grasp.state==14 && push_pos==-48 && height_pos==10 && zhuashou.target_angle==0);
 assert(last_rpm==200);request(10,2,1);finish();assert(yuantai.target_angle==54.9f);
 request(12,2,1);finish();assert(zhuashou.target_angle==44);
 request(8,2,1);assert(!grasp.active && grasp.state==5);
 /* Interrupt every possible word write, including the final commit marker.
    The previous committed bank must remain available on the next boot. */
 for(i=0;i<sizeof(GraspRecord)/4;i++) {
  grasp_init();request(1,1,1);grasp.draft.value[GP_RAW]=1800;fail_word=(int)i;
  request(7,1,1);assert(grasp.state==11);grasp_init();assert(grasp.saved.value[GP_RAW]==1759);
 }
 fail_word=-1;grasp_init();request(1,1,1);grasp.draft.value[GP_RAW]=1800;request(7,1,1);
 assert(grasp.state==4);grasp_init();assert(grasp.saved.value[GP_RAW]==1800);
 bank1[0]^=1;grasp_init();assert(grasp.saved.value[GP_RAW]==1759);
 puts("Grasp runtime: bounds, CRC corruption, duplicate replay, zero gate, interruptible motion, bank recovery passed");return 0;
}
