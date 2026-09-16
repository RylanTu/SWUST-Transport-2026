#include "grasp_params.h"
#include <string.h>
#include <stddef.h>
#include <stdio.h>
GraspState grasp;
const char * const gp_names[GP_COUNT]={"\xE5\x87\x86\xE5\xA4\x87\xE8\xA7\x92\xE5\xBA\xA6","\xE5\x8E\x9F\xE6\x96\x99\xE4\xB8\xAD\xE5\xBF\x83\xE8\xA7\x92","\xE4\xBD\x8D\xE7\xBD\xAE\x32\xE8\xA7\x92\xE5\xBA\xA6\xE5\x81\x8F\xE7\xA7\xBB","\xE4\xBD\x8D\xE7\xBD\xAE\x33\xE8\xA7\x92\xE5\xBA\xA6\xE5\x81\x8F\xE7\xA7\xBB","\xE4\xBD\x8D\xE7\xBD\xAE\x31\xE6\x8A\x93\xE5\x8F\x96\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x32\xE6\x8A\x93\xE5\x8F\x96\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x33\xE6\x8A\x93\xE5\x8F\x96\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x31\xE6\x8E\xA5\xE8\xBF\x91\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x32\xE6\x8E\xA5\xE8\xBF\x91\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x33\xE6\x8E\xA5\xE8\xBF\x91\xE9\xAB\x98\xE5\xBA\xA6","\xE6\x8F\x90\xE8\xB5\xB7\xE9\xAB\x98\xE5\xBA\xA6","\xE5\xB9\xB3\xE5\x8F\xB0\xE6\x94\xBE\xE7\xBD\xAE\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x31\xE4\xBC\xB8\xE5\x87\xBA\xE8\xB7\x9D\xE7\xA6\xBB","\xE4\xBD\x8D\xE7\xBD\xAE\x32\xE4\xBC\xB8\xE5\x87\xBA\xE8\xB7\x9D\xE7\xA6\xBB","\xE4\xBD\x8D\xE7\xBD\xAE\x33\xE4\xBC\xB8\xE5\x87\xBA\xE8\xB7\x9D\xE7\xA6\xBB","\xE6\x94\xB6\xE5\x9B\x9E\xE8\xB7\x9D\xE7\xA6\xBB","\xE5\xA4\xB9\xE7\x88\xAA\xE5\xBC\xA0\xE5\xBC\x80\xE8\xA7\x92\xE5\xBA\xA6","\xE5\xA4\xB9\xE7\x88\xAA\xE9\x97\xAD\xE5\x90\x88\xE8\xA7\x92\xE5\xBA\xA6","\xE5\xA4\xB9\xE7\xB4\xA7\xE5\x81\x9C\xE7\x95\x99\xE6\x97\xB6\xE9\x97\xB4","\xE5\x8D\x87\xE9\x99\x8D\xE9\x80\x9F\xE5\xBA\xA6","\xE4\xBC\xB8\xE7\xBC\xA9\xE9\x80\x9F\xE5\xBA\xA6","\xE8\x88\xB5\xE6\x9C\xBA\xE5\x8A\xA8\xE4\xBD\x9C\xE6\x97\xB6\xE9\x97\xB4","\xE4\xBD\x8D\xE7\xBD\xAE\x32\xE4\xB8\xAD\xE9\x97\xB4\xE9\xAB\x98\xE5\xBA\xA6","\xE4\xBD\x8D\xE7\xBD\xAE\x32\xE4\xB8\xAD\xE9\x97\xB4\xE6\x94\xB6\xE5\x9B\x9E","\xE8\xBD\xAC\xE5\x90\x91\xE5\x89\x8D\xE6\x94\xB6\xE5\x9B\x9E\xE8\xB7\x9D\xE7\xA6\xBB","\xE4\xBD\x8D\xE7\xBD\xAE\x31\xE6\x8E\xA5\xE8\xBF\x91\xE4\xBC\xB8\xE5\x87\xBA"};
const char * const gp_keys[GP_COUNT]={"GP_D_HOME","GP_D_RAW","GP_D_OFFSET2","GP_D_OFFSET3","GP_D_GRAB1","GP_D_GRAB2","GP_D_GRAB3","GP_D_APPROACH1","GP_D_APPROACH2","GP_D_APPROACH3","GP_D_LIFT","GP_D_PLATFORM","GP_D_PUSH1","GP_D_PUSH2","GP_D_PUSH3","GP_D_RETRACT","GP_D_OPEN","GP_D_CLOSE","GP_D_SETTLE","GP_D_LIFT_SPEED","GP_D_PUSH_SPEED","GP_D_SERVO_MS","GP_D_MID_HEIGHT","GP_D_MID_RETRACT","GP_D_TURN_RETRACT","GP_D_APPROACH_PUSH"};
const int32_t gp_min[GP_COUNT]={258,258,-500,-500,0,0,0,0,0,0,0,0,-1220,-1220,-1220,-1220,0,0,0,20,20,100,0,-1220,-1220,-1220};
const int32_t gp_max[GP_COUNT]={3500,3500,500,500,135,135,135,135,135,135,135,135,650,650,650,650,600,600,3000,2000,2000,3000,135,650,650,650};
const int32_t gp_scale[GP_COUNT]={10,10,10,10,1,1,1,1,1,1,1,1,10,10,10,10,10,10,1,1,1,1,1,10,10,10};
const int32_t gp_step[GP_COUNT]={1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,10,10,10,10,1,1,1,1};
static const int32_t defaults[GP_COUNT]=GP_DEFAULT_VALUES;
void gp_defaults(GraspValues *v) {memcpy(v->value,defaults,sizeof(defaults));}
int gp_valid(const GraspValues *v) {
 unsigned i;
 for(i=0;i<GP_COUNT;++i) if(v->value[i]<gp_min[i] || v->value[i]>gp_max[i]) return 0;
 if(v->value[GP_RAW]+v->value[GP_OFFSET2]<258 || v->value[GP_RAW]+v->value[GP_OFFSET2]>3500 ||
    v->value[GP_RAW]+v->value[GP_OFFSET3]<258 || v->value[GP_RAW]+v->value[GP_OFFSET3]>3500) return 0;
 if(v->value[GP_LIFT]>v->value[GP_GRAB1] || v->value[GP_LIFT]>v->value[GP_GRAB2] || v->value[GP_LIFT]>v->value[GP_GRAB3]) return 0;
 if(v->value[GP_CLOSE]>v->value[GP_OPEN]) return 0;
 return 1;
}
int gp_adjust(GraspValues *v,unsigned p,int32_t delta) {
 GraspValues next=*v;
 if(p>=GP_COUNT || delta < -1000 || delta > 1000) return 0;
 next.value[p]+=delta;if(!gp_valid(&next)) return 0;*v=next;return 1;
}
uint32_t gp_crc(const GraspRecord *r) {
 const uint8_t *p=(const uint8_t *)r;uint32_t crc=0xFFFFFFFFU;unsigned i,j;
 for(i=0;i<offsetof(GraspRecord,crc);++i) {crc^=p[i];for(j=0;j<8;++j) crc=(crc>>1)^((crc&1)?0xEDB88320U:0);}
 return ~crc;
}
int gp_record_valid(const GraspRecord *r) {return r->magic==0x47525031U && r->version==1 && r->commit==0x434F4D54U && r->crc==gp_crc(r) && gp_valid(&r->values);}
int gp_record_newer(uint32_t a,uint32_t b) {return (int32_t)(a-b)>0;}
void gp_format_value(unsigned p,const GraspValues *values,char *output,unsigned size) {
 int32_t v;const char *unit;
 if(!output || !size)return;if(p>=GP_COUNT || !values){output[0]=0;return;}v=values->value[p];
 unit=p<=GP_OFFSET3 || p==GP_OPEN || p==GP_CLOSE?"deg":
  (p==GP_SETTLE || p==GP_SERVO_MS?"ms":(p==GP_LIFT_SPEED || p==GP_PUSH_SPEED?"rpm":"mm"));
 if(gp_scale[p]==10)snprintf(output,size,"%s=%ld / %s%ld.%ld%s",gp_keys[p],(long)v,
  v<0?"-":"",(long)(v<0?-v:v)/10,(long)(v<0?-v:v)%10,unit);
 else snprintf(output,size,"%s=%ld / %ld%s",gp_keys[p],(long)v,(long)v,unit);
}
int32_t grasp_value(unsigned p) {return p<GP_COUNT?grasp.saved.value[p]:0;}
float grasp_raw_angle(unsigned pos) {int32_t a=grasp_value(GP_RAW);if(pos==2)a+=grasp_value(GP_OFFSET2);if(pos==3)a+=grasp_value(GP_OFFSET3);return a/10.0f+7.9f;}

#ifndef GRASP_HOST
#include "stm32f4xx.h"
#include "PWM.h"
#include "Emm_V5.h"
#include "delay.h"
#include <math.h>
extern Servo_t yuantai,zhuashou;
#define GP_BANK0 0x080C0000U
#define GP_BANK1 0x080E0000U
#if GRASP_TUNING_ENABLED
static int bank=-1;
static uint32_t record_sequence=0;
static int store(void) {
 GraspRecord r;uintptr_t addr=bank==0?GP_BANK1:GP_BANK0;unsigned i;FLASH_Status status;
 r.magic=0x47525031U;r.version=1;r.sequence=record_sequence+1;r.values=grasp.draft;r.crc=gp_crc(&r);r.commit=0x434F4D54U;
 FLASH_Unlock();FLASH_ClearFlag(FLASH_FLAG_EOP|FLASH_FLAG_OPERR|FLASH_FLAG_WRPERR|FLASH_FLAG_PGAERR|FLASH_FLAG_PGPERR|FLASH_FLAG_PGSERR);
 status=FLASH_EraseSector(bank==0?FLASH_Sector_11:FLASH_Sector_10,VoltageRange_3);
 if(status==FLASH_COMPLETE) for(i=0;i<sizeof(r)/4;++i) {status=FLASH_ProgramWord(addr+4*i,((uint32_t *)&r)[i]);if(status!=FLASH_COMPLETE)break;}
 FLASH_Lock();
 if(status!=FLASH_COMPLETE || !gp_record_valid((const GraspRecord *)addr)) return 0;
 bank=bank==0?1:0;record_sequence=r.sequence;grasp.saved=grasp.draft;grasp.dirty=0;return 1;
}
static void servo_target(Servo_t *s,float angle) {__disable_irq();s->start_angle=s->current_angle;s->t=0;s->target_angle=angle;s->time=grasp.draft.value[GP_SERVO_MS];s->moving_flag=1;__enable_irq();}
static void stop(void) {
 Emm_V5_Stop_Now(5,0);Emm_V5_Stop_Now(6,0);
 __disable_irq();yuantai.target_angle=yuantai.start_angle=yuantai.current_angle;yuantai.t=0;
 zhuashou.target_angle=zhuashou.start_angle=zhuashou.current_angle;zhuashou.t=0;
 yuantai.moving_flag=zhuashou.moving_flag=0;__enable_irq();
 grasp.busy=0;grasp.reference_valid=0;grasp.state=8;
}
static void motion(int axis,float target) {
 float push,height,distance,pulses;uint16_t rpm;unsigned duration;
 grasp_axes_read(&push,&height);grasp.target_push=push;grasp.target_height=height;
 if(axis==0 || axis==3) {servo_target(axis==0?&yuantai:&zhuashou,target);duration=grasp.draft.value[GP_SERVO_MS]+100;}
 else {
   distance=target-(axis==1?height:push);rpm=(uint16_t)grasp.draft.value[axis==1?GP_LIFT_SPEED:GP_PUSH_SPEED];if(rpm>200)rpm=200;
   pulses=fabsf(distance)*(axis==1?80.0f:25.465f);
   if(pulses>0) Emm_V5_Pos_Control(axis==1?5:6,distance>0?0:1,rpm,200,(uint32_t)pulses,0,0);
   if(axis==1)grasp.target_height=target;else grasp.target_push=target;
   duration=pulses>0?(unsigned)(pulses*6000.0f/(320*rpm))+10*rpm+400:20;
 }
 grasp.ticks=(uint16_t)((duration+19)/20);grasp.busy=1;grasp.state=3;
}
static int trial(void) {
 unsigned p=grasp.param;int32_t v=grasp.draft.value[p];float a;
 if(p<=GP_OFFSET3) {a=grasp.draft.value[GP_RAW];if(p==GP_HOME)a=grasp.draft.value[GP_HOME];else if(p==GP_OFFSET2)a+=grasp.draft.value[GP_OFFSET2];else if(p==GP_OFFSET3)a+=grasp.draft.value[GP_OFFSET3];else if(grasp.position==2)a+=grasp.draft.value[GP_OFFSET2];else if(grasp.position==3)a+=grasp.draft.value[GP_OFFSET3];motion(0,a/10);}
 else if((p>=GP_GRAB1 && p<=GP_PLATFORM) || p==GP_MID_HEIGHT)motion(1,(float)v);
 else if((p>=GP_PUSH1 && p<=GP_RETRACT) || p>=GP_MID_RETRACT)motion(2,v/10.0f);
 else if(p==GP_OPEN || p==GP_CLOSE)motion(3,v/10.0f);
 else return 0;
 return 1;
}
static void sequence_step(void) {
 int32_t *v=grasp.draft.value;unsigned pos=grasp.position-1;float angle=(v[GP_RAW]+(pos==1?v[GP_OFFSET2]:(pos==2?v[GP_OFFSET3]:0)))/10.0f;
 if(grasp.action==10) { /* retract, lift, home; retain gripper state */
  if(grasp.phase==0)motion(2,v[GP_RETRACT]/10.0f);else if(grasp.phase==1)motion(1,(float)v[GP_LIFT]);else if(grasp.phase==2)motion(0,v[GP_HOME]/10.0f);else {grasp.busy=0;grasp.state=14;}
 } else {
  switch(grasp.phase) {
   case 0:motion(3,v[GP_OPEN]/10.0f);break;
   case 1:motion(2,v[GP_RETRACT]/10.0f);break;
   case 2:motion(1,(float)v[GP_LIFT]);break;
   case 3:motion(0,angle);break;
   case 4:motion(1,(float)v[GP_APPROACH1+pos]);break;
   case 5:motion(2,v[GP_PUSH1+pos]/10.0f);break;
   case 6:motion(1,(float)v[GP_GRAB1+pos]);break;
   case 7:motion(3,v[GP_CLOSE]/10.0f);break;
   case 8:grasp.ticks=(uint16_t)((v[GP_SETTLE]+19)/20+1);grasp.busy=1;break;
   case 9:motion(1,(float)v[GP_LIFT]);break;
   case 10:motion(2,v[GP_RETRACT]/10.0f);break;
   default:grasp.busy=0;grasp.state=14;break;
  }
 }
}
#endif
void grasp_init(void) {
#if GRASP_TUNING_ENABLED
 const GraspRecord *a=(const GraspRecord *)GP_BANK0,*b=(const GraspRecord *)GP_BANK1;const GraspRecord *r=0;
 bank=-1;record_sequence=0;
#endif
 memset(&grasp,0,sizeof(grasp));gp_defaults(&grasp.saved);
#if GRASP_TUNING_ENABLED
 if(gp_record_valid(a)) {r=a;bank=0;}if(gp_record_valid(b) && (!r || gp_record_newer(b->sequence,r->sequence))) {r=b;bank=1;}
 if(r){grasp.saved=r->values;record_sequence=r->sequence;}
#else
 grasp.reference_valid=1;
#endif
 grasp.draft=grasp.saved;grasp.position=1;
}
void grasp_request(uint16_t seq,uint16_t action,uint8_t position,uint32_t step) {
 if(action<1 || action>15 || position<1 || position>3 || (step!=1 && step!=10))return;
 if(grasp.sequence==seq && grasp.token==action && grasp.last_zone==position && grasp.last_mask==step)return;
 if(grasp.active && action!=1 && action!=15 && (int16_t)(seq-grasp.sequence)<=0)return;
 if(grasp.busy && action!=1 && action!=15 && action!=8)return;
 grasp.sequence=seq;grasp.token=action;grasp.last_zone=position;grasp.last_mask=step;grasp.position=position;
#if !GRASP_TUNING_ENABLED
 if(action==1) {if(!grasp.active){grasp.draft=grasp.saved;grasp.active=1;grasp.param=0;}grasp.state=15;return;}
 if(!grasp.active){grasp.state=15;return;}
 if(action==8){grasp.active=0;grasp.state=5;return;}
 if(action==2){grasp.param=(grasp.param+GP_COUNT-1)%GP_COUNT;grasp.state=15;return;}
 if(action==3){grasp.param=(grasp.param+1)%GP_COUNT;grasp.state=15;return;}
 grasp.state=15;return;
#else
 if(action==1) {if(grasp.active){grasp.state=grasp.busy?3:9;return;}grasp.draft=grasp.saved;grasp.active=1;grasp.param=0;grasp.dirty=0;grasp.state=grasp.reference_valid?2:1;return;}
 if(!grasp.active){grasp.state=9;return;}
 if(action==15){stop();return;}
 if(action==8){if(grasp.busy)stop();grasp.draft=grasp.saved;grasp.active=0;grasp.state=5;return;}
 if(action==2){grasp.param=(grasp.param+GP_COUNT-1)%GP_COUNT;grasp.state=2;return;}
 if(action==3){grasp.param=(grasp.param+1)%GP_COUNT;grasp.state=2;return;}
 if(action==4 || action==5){if(gp_adjust(&grasp.draft,grasp.param,(action==4?-1:1)*(int32_t)step*gp_step[grasp.param])){grasp.dirty=1;grasp.state=2;}else grasp.state=10;return;}
 if(action==7){grasp.state=store()?4:11;return;}
 if(action==9){grasp_axes_zero();grasp.reference_valid=1;grasp.state=6;return;}
 if(action==14){gp_defaults(&grasp.draft);grasp.dirty=1;grasp.state=7;return;}
 if(!grasp.reference_valid){grasp.state=12;return;}
 grasp.phase=0;grasp.action=(uint8_t)action;
 if(action==6){if(!trial())grasp.state=13;}
 else if(action==10 || action==11)sequence_step();
 else if(action==12 || action==13)motion(3,grasp.draft.value[action==12?GP_OPEN:GP_CLOSE]/10.0f);
#endif
}
int grasp_tick(void) {
#if !GRASP_TUNING_ENABLED
 return 0;
#else
 if(!grasp.busy)return 0;
 if(grasp.ticks && --grasp.ticks)return 0;
 grasp_axes_commit(grasp.target_push,grasp.target_height);
 if(grasp.action==10 || grasp.action==11){++grasp.phase;sequence_step();}else {grasp.busy=0;grasp.state=14;}
 return 1;
#endif
}
void grasp_open(void) {set_zhuashou_Angle(grasp_value(GP_OPEN)/10.0f+1.0f,(float)grasp_value(GP_SERVO_MS));}
void grasp_close(void) {set_zhuashou_Angle(grasp_value(GP_CLOSE)/10.0f+1.0f,(float)grasp_value(GP_SERVO_MS));delay_ms1((int)grasp_value(GP_SETTLE));}
#endif
