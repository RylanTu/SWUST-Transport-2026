#ifndef TRAY_YAW_GATE_H
#define TRAY_YAW_GATE_H
/* 角度就是实际PWM角；先发布阈值、最后发布槽位，TIM2按槽位读取。 */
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
    /* 检查目标角，避免机械臂转回车上时误启动转盘。 */
    if(slot && actual>=gate->threshold && target>=gate->threshold) {
        gate->slot=0;
        return slot;
    }
    return 0;
}
#endif
