#ifndef PLACEMENT_CONFIG_H
#define PLACEMENT_CONFIG_H
#include "robot_build_config.h"

/* 放置姿态依次为滑台绝对位置mm、升降软件位置mm、机械臂实际角度；确认位表示可用于正式流程。 */
typedef struct {
    float push_mm;
    int lift_mm;
    float yaw_command_deg;
    unsigned char confirmed;
} PlacementPose;

/* 滑台位置使用正数；10mm收回路点与车上抓放的1mm位置分开。 */
extern const float ARM_RETRACT_PUSH_MM;
/* 加工及暂存三圆检测前将空夹爪滑台收回。 */
extern const float STATION_DETECT_PUSH_MM;
/* 速度单位RPM；升降优先抬起，动作等待时间根据速度重新估算。 */
extern const int ARM_PUSH_SPEED_RPM;
extern const int ARM_FINAL_RETRACT_SPEED_RPM;
extern const int ARM_LIFT_SPEED_RPM;
/* 滑台≤20mm且升降≤30mm的区域禁止两轴同时移动；限制的是运动路径，不是目标是否可选。 */
extern const float ARM_PARALLEL_PUSH_MIN_MM;
extern const int ARM_PARALLEL_LIFT_MIN_MM;
extern const float ARM_PARALLEL_PUSH_WAYPOINT_MM;
extern const int ARM_PARALLEL_LIFT_WAYPOINT_MM;
/* 升降小于25mm且滑台到让位路点后，才允许机械臂旋转。 */
extern const int ARM_YAW_START_LIFT_MM;
/* 从车上取料后，机械臂向外转到此实际角度才启动转盘，避免撞到下一物块。 */
extern const float TRAY_INDEX_ARM_CLEAR_YAW_DEG;

/* 车上抓取和放置高度分别设置，都是升降软件位置；抓取指从车上取走，放置指放到车上。 */
extern const int TRAY_PICKUP_LIFT_MM;
extern const int TRAY_DROPOFF_LIFT_MM;
/* 仅粗加工中间位：夹爪闭合插值完成后额外等待，确保先夹紧再上抬，最后一次取料也适用。 */
extern const int ROUGH_CENTER_GRIP_SETTLE_MS;
/* 粗加工最后放置到第一次取回之间的空夹爪过渡参数。 */
extern const int ROUGH_TRANSFER_BLOCK_HEIGHT_MM;
extern const int ROUGH_TRANSFER_CLEARANCE_MM;
/* 从车上抓取高度上抬的相对行程；升降数值向下增大，此处不是绝对高度。 */
extern const int TRAY_PICKUP_CLEARANCE_MM;
#define TRAY_PICKUP_TURN_LIFT_MM (TRAY_PICKUP_LIFT_MM > TRAY_PICKUP_CLEARANCE_MM ? \
    TRAY_PICKUP_LIFT_MM - TRAY_PICKUP_CLEARANCE_MM : 0)
extern const PlacementPose placement_tray;

/* 地面槽位1、2、3对应完整姿态，角度和推出量一起匹配；车上转盘编号和任务槽位编号独立。 */
extern const PlacementPose placement_rough_flat[3];
extern const PlacementPose placement_rough_pickup[3];
/* 粗加工和暂存按地面槽位1、2、3放置；粗加工取回也按1、2、3，颜色对应关系不变。 */
extern const unsigned char station_slot_order[3];
extern const PlacementPose placement_temp_flat[3];
/* 下层物块高度60mm，码垛升降软件位置比平放减少60mm；实际平放高度以姿态表为准。 */
extern const int PLACEMENT_BLOCK_STACK_HEIGHT_MM;
extern const PlacementPose placement_temp_stack[3];

#endif
