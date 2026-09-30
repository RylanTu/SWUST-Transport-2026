#ifndef TRAY_YAW_GATE_H
#define TRAY_YAW_GATE_H
/* Physical PWM angle, without the arm API's +7.9 degree command offset.
 * Publication order is threshold first, slot last; TIM2 consumes the slot. */
typedef struct {
    volatile float threshold;
    volatile unsigned slot;
} TrayYawGate;
static void tray_yaw_gate_arm(TrayYawGate *gate,unsigned slot,float threshold)
{
    gate->slot=0;
    gate->threshold=threshold;
    gate->slot=slot;
}
static unsigned tray_yaw_gate_take(TrayYawGate *gate,float actual,float target)
{
    unsigned slot=gate->slot;
    /* Target prevents triggering on a return toward the tray. */
    if(slot && actual>=gate->threshold && target>=gate->threshold) {
        gate->slot=0;
        return slot;
    }
    return 0;
}
#endif
