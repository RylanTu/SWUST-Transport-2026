#ifndef MOTOR_FEEDBACK_H
#define MOTOR_FEEDBACK_H
#include <stdint.h>

/* Emm firmware, fixed 0x6B checksum. CAN carries no address byte.
 * 0x33/0x36: code, sign, big-endian magnitude (65536/rev), checksum.
 * 0x3A: code, flags, checksum. The application uses only motors 5 and 6. */
typedef struct {
    int64_t position, target;
    uint32_t position_seq, target_seq, flags_seq, reply_seq;
    uint32_t home_seq, home_done_seq, home_config_seq;
    uint8_t home_flags, home_reply, home_config_reply;
    uint8_t flags, command_error;
} MotorFeedback;

static int motor_feedback_decode(MotorFeedback *f,const uint8_t *data,unsigned len)
{
    uint32_t magnitude;
    int64_t value;
    if(len==7 && (data[0]==0x36 || data[0]==0x33) &&
       data[1]<=1 && data[6]==0x6B) {
        magnitude=((uint32_t)data[2]<<24)|((uint32_t)data[3]<<16)|
                  ((uint32_t)data[4]<<8)|data[5];
        value=data[1] ? -(int64_t)magnitude:(int64_t)magnitude;
        if(data[0]==0x36) { f->position=value; ++f->position_seq; }
        else { f->target=value; ++f->target_seq; }
        return 1;
    }
    if(len==3 && data[2]==0x6B) {
        if(data[0]==0x3A) { f->flags=data[1];++f->flags_seq;return 1; }
        if(data[0]==0x3B) { f->home_flags=data[1];++f->home_seq;return 1; }
        if(data[0]==0x4C) {
            f->home_config_reply=data[1];++f->home_config_seq;return 1;
        }
        if(data[0]==0x9A) {
            f->home_reply=data[1];++f->home_done_seq;return 1;
        }
        if(data[0]==0xFD) {
            ++f->reply_seq;
            f->command_error=(data[1]==0xE2 || data[1]==0xEE);
            return 1;
        }
    }
    return 0;
}
#endif
