#ifndef RAW_COLOR_FIRST_H
#define RAW_COLOR_FIRST_H
#include <stdint.h>

/* 颜色c使用第c−1位；车上槽位跟随任务码，不跟随夹取先后。 */
typedef struct {
    uint8_t wanted[3];
    uint8_t loaded[3];
    uint8_t remaining;
} RawTrayInventory;

static uint8_t raw_colour_bit(uint8_t colour)
{ return colour >= 1 && colour <= 6 ? (uint8_t)(1U << (colour-1)) : 0; }

static uint8_t raw_colour_mask(const uint8_t colours[3])
{ return raw_colour_bit(colours[0]) | raw_colour_bit(colours[1]) | raw_colour_bit(colours[2]); }

static void raw_tray_begin(RawTrayInventory *tray,const uint8_t colours[3])
{
    uint8_t i;
    for(i=0;i<3;++i) {tray->wanted[i]=colours[i];tray->loaded[i]=0;}
    tray->remaining=raw_colour_mask(colours);
}

static uint8_t raw_tray_destination(const RawTrayInventory *tray,uint8_t colour)
{
    uint8_t i;
    if(!(tray->remaining & raw_colour_bit(colour))) return 0;
    for(i=0;i<3;++i) if(tray->wanted[i]==colour && !tray->loaded[i]) return i+1;
    return 0;
}

/* 物块已松开放到车上后才提交槽位记录。 */
static uint8_t raw_tray_commit(RawTrayInventory *tray,uint8_t colour)
{
    uint8_t slot=raw_tray_destination(tray,colour);
    if(!slot) return 0;
    tray->loaded[slot-1]=colour;
    tray->remaining &= (uint8_t)~raw_colour_bit(colour);
    return 1;
}

/* 无状态请求：&HH换行携带全部待取颜色位图；Jetson重启后无需恢复先前取料记录。 */
static void raw_pending_request(uint8_t mask)
{
    static const char hex[]="0123456789ABCDEF";
    Serial_SendByte('&');
    Serial_SendByte((uint8_t)hex[(mask>>4)&15]);
    Serial_SendByte((uint8_t)hex[mask&15]);
    Serial_SendByte('\n');
}
#endif
