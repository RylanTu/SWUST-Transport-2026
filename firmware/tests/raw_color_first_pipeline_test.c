#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define RAW_COLOR_FIRST_ENABLED 1
#define SERIAL_MSG_POSITION 'P'
#define SERIAL_MSG_ERROR 'E'
#define YAW_RAW_CENTER_ANGLE_DEG 180.0f
#define YAW_HOME_ANGLE_DEG 52.9f
#include "../app/placement_config.h"
typedef struct {uint8_t color_order[2][3];} TaskPlan;
typedef struct {unsigned grasp_ok;} MatchStats;
static uint8_t Serial_RxPacket[10],Serial_RxFlag,Serial_RxType;
static uint8_t order[3],wanted[3],prefetched=255,inject_bad,defer_last;
static unsigned requests,picked,platforms[5],platform_count,waits,closed,final_destination;
static char command[4];static unsigned command_size;
static float camera_yaw=180;
static void Serial_ClearRxPacket(void) {Serial_RxFlag=0;memset(Serial_RxPacket,0,9);}
static void Serial_SendByte(uint8_t ch) {
    const char *uv="03990162";
    assert(command_size<4);command[command_size++]=ch;
    if(ch!='\n') return;
    assert(command_size==4 && command[0]=='&' && camera_yaw==180);
    {unsigned mask;char hex[3]={command[1],command[2],0};assert(sscanf(hex,"%x",&mask)==1);
     unsigned expect=0,i;for(i=picked;i<3;++i)expect|=1U<<(order[i]-1);
     assert(mask==expect);}
    ++requests;command_size=0;
    memcpy(Serial_RxPacket,uv,8);Serial_RxPacket[8]='0'+order[picked];Serial_RxPacket[9]='F';
    if(inject_bad==1 && picked==1) {Serial_RxPacket[8]='0'+order[0];inject_bad=0;}
    else if(inject_bad==2 && picked==1) {Serial_RxPacket[8]='0';inject_bad=0;}
    else if(inject_bad==3 && picked==1) {memcpy(Serial_RxPacket,"99990162",8);inject_bad=0;}
    else if(inject_bad==4 && picked==1) {Serial_RxPacket[9]='0';inject_bad=0;}
    Serial_RxType='P';Serial_RxFlag=1;
}
static uint8_t Serial_GetRxMessage(uint8_t kind) {if(Serial_RxFlag && kind==Serial_RxType){Serial_RxFlag=0;return 1;}return 0;}
static uint8_t Serial_GetRxFlag(void){Serial_RxFlag=0;return 1;}
static void delay_ms1(int ms){(void)ms;}
static void hmi_show_vision_state(const char *s){(void)s;}
static void hmi_show_stats(const MatchStats *s,int x){(void)s;(void)x;}
static uint8_t raw_position_failed(void){return 0;}
static void set_zhuashou_kai(void){if(closed){++picked;closed=0;}}
static void grip_close_and_wait(void){assert(!closed);closed=1;}
static void set_wukuaipingtai_weizhi(int slot){assert(platform_count<5);platforms[platform_count++]=slot;}
static void wait_tray(void){++waits;assert(platform_count && platforms[platform_count-1]>=1);}
static int move_all(float push,uint16_t s,uint8_t a,float lift,uint16_t ls,uint8_t la,float yaw,float ys)
{(void)push;(void)s;(void)a;(void)lift;(void)ls;(void)la;(void)ys;camera_yaw=yaw;return 0;}
static uint8_t first_ready(uint8_t batch){uint8_t ready=prefetched==batch;prefetched=255;return ready;}
static uint8_t last_transfer(uint8_t batch,uint8_t count,MatchStats *stats,float push,float lift,float yaw)
{(void)batch;(void)push;(void)lift;(void)yaw;if(!defer_last || count!=2)return 0;
 assert(picked==2 && closed);final_destination=platforms[platform_count-1];wait_tray();set_zhuashou_kai();++stats->grasp_ok;return 1;}
#define RAW_HEIGHT_FIRST_POSITION_READY(b) first_ready(b)
#define RAW_HEIGHT_WAIT_TRAY() wait_tray()
#define RAW_HEIGHT_LAST_GRASP_COMPLETE(b,c,s,p,l,y) last_transfer(b,c,s,p,l,y)
/* Pipeline tests complete simulated motor commands immediately. */
static int move_all1(float p,uint16_t ps,uint8_t pa,float l,uint16_t ls,uint8_t la,float y,float ys)
{return move_all(p,ps,pa,l,ls,la,y,ys);}
static void arm_wait_push(void) {}
static uint8_t yuantai_motion_done(void) {return 1;}
static void arm_retract_begin(float p,int l,float y,float f,uint16_t ps,uint16_t ls)
{(void)p;(void)l;(void)y;(void)f;(void)ps;(void)ls;}
#define RAW_HEIGHT_LAST_GRASP_DEFER(b,c,s,p,l,y) 0
#include "../app/raw_height_grasp.h"
static void run(const uint8_t colours[3],const uint8_t sequence[3],unsigned pre,unsigned bad,unsigned defer,unsigned batch){
    TaskPlan plan={{{0}}};MatchStats stats={0};unsigned i;
    for(i=0;i<3;++i){plan.color_order[batch][i]=colours[i];wanted[i]=colours[i];order[i]=sequence[i];}
    requests=picked=platform_count=waits=closed=final_destination=command_size=0;
    camera_yaw=180;prefetched=255;inject_bad=bad;defer_last=defer;Serial_ClearRxPacket();
    if(pre){raw_pending_request(raw_colour_mask(colours));prefetched=batch;}
    assert(raw_height_collect(batch,&plan,&stats));
    assert(stats.grasp_ok==3 && picked==3 && waits==3 && !raw_tray_inventory.remaining);
    assert(requests==3+(bad!=0));
    for(i=0;i<3;++i){assert(raw_tray_inventory.loaded[i]==colours[i]);assert(colours[platforms[i]-1]==sequence[i]);}
    if(defer){assert(platform_count==3);assert(final_destination==platforms[2]);}
    else{assert(platform_count==4 && platforms[3]==1);}
}
int main(void){
    const uint8_t colours[2][3]={{1,2,3},{1,5,6}};unsigned b,a,c,d,pre,bad;
    for(b=0;b<2;++b)for(a=0;a<3;++a)for(c=0;c<3;++c)for(d=0;d<3;++d){
        uint8_t sequence[3];if(a==c || a==d || c==d)continue;
        sequence[0]=colours[b][a];sequence[1]=colours[b][c];sequence[2]=colours[b][d];
        for(pre=0;pre<2;++pre)for(bad=0;bad<5;++bad){run(colours[b],sequence,pre,bad,0,b);run(colours[b],sequence,pre,bad,1,b);}
    }
    puts("colour-first: 240 batch/permutation/prefetch/retry/final-slot cases passed");return 0;
}
