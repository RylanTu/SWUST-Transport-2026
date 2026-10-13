#ifndef RAW_COLOR_FIRST_H
#define RAW_COLOR_FIRST_H
#include <stdint.h>

/* Colour c uses bit c-1. Tray positions follow the task, not pickup order. */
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

/* Commit only after the block has been released onto the vehicle. */
static uint8_t raw_tray_commit(RawTrayInventory *tray,uint8_t colour)
{
    uint8_t slot=raw_tray_destination(tray,colour);
    if(!slot) return 0;
    tray->loaded[slot-1]=colour;
    tray->remaining &= (uint8_t)~raw_colour_bit(colour);
    return 1;
}

/* Stateless request: &HH\n contains the complete pending-colour mask.
 * A Jetson restart does not need to reconstruct earlier pickup replies. */
static void raw_pending_request(uint8_t mask)
{
    static const char hex[]="0123456789ABCDEF";
    Serial_SendByte('&');
    Serial_SendByte((uint8_t)hex[(mask>>4)&15]);
    Serial_SendByte((uint8_t)hex[mask&15]);
    Serial_SendByte('\n');
}
#endif
