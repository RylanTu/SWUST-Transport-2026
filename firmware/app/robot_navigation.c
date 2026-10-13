#include "robot_internal.h"
#include "raw_color_first.h"
static float nav_road_direction(void);
static uint8_t station_acquire_position(uint8_t coarse_command,uint8_t *position_ready);

static char tjcstr[100];

/* Decode the current coarse/fine vision packet into local offsets. */
static void station_decode_offset(uint8_t fine, float *x, float *y)
{
    int u=(Serial_RxPacket[0]-'0')*1000+(Serial_RxPacket[1]-'0')*100+(Serial_RxPacket[2]-'0')*10+Serial_RxPacket[3]-'0';
    int v=(Serial_RxPacket[4]-'0')*1000+(Serial_RxPacket[5]-'0')*100+(Serial_RxPacket[6]-'0')*10+Serial_RxPacket[7]-'0';
    if(fine) { *x=u-955;
    *y=v-519;
    return; }
    *x=(u-316)*1.1805555;
    *y=(v-238)*1.1805555;
    if(Serial_RxPacket[8]=='1') *x+=150;
    if(Serial_RxPacket[8]=='3') *x-=150;
}
#define STATION_HEADING_TOLERANCE_DEG NAV_STATION_HEADING_TOLERANCE_DEG
#define STATION_COARSE_TOLERANCE_MM 5.0f
#define STATION_FINE_TOLERANCE_MM 3.0f
#define STATION_COARSE_STEP_MM 80.0f
#define STATION_FINE_STEP_MM 60.0f
#define STATION_FINE_RETRY_STEP_MM 20.0f
#define STATION_FINE_RETRY_TOTAL_MM 80.0f
#define STATION_FINE_RETRY_MAX 6
#define STATION_PAIR_SEARCH_MAX 3
#define STATION_PAIR_SEARCH_STEP_MM 80.0f
#include "station_fine_geometry.h"
#include "station_one_pass.h"

static uint8_t nav_edge_index(uint8_t a,uint8_t b);
static uint8_t nav_edge_open(uint32_t mask,uint8_t a,uint8_t b);
static void nav_floyd(uint32_t mask);
static uint8_t nav_extract(uint8_t from,uint8_t to,NavLeg *leg);
static const NavLeg *nav_cached_leg(uint8_t zone,uint32_t mask,uint8_t from,uint8_t to);
static uint8_t nav_raw_longitudinal_leg(const NavLeg *leg,Station from,Station to);
static float nav_raw_longitudinal_extra(Station from,Station to);
static void nav_road_delta(const NavLeg *leg,uint8_t index,uint8_t shorten,
                           float extra,float *dx,float *dy);
static void nav_require_motion(void);
static void nav_world_translate(float x,float y,int speed);
static void nav_start_diagonal(float x,float y);
static void nav_compensate_raw_arrival(Station target,float *dx,float *dy);
static void nav_undo_node_trim(void);
static void nav_apply_node_trim(uint8_t node);
static uint8_t nav_turn_checked(float yaw);
static void nav_turn(float yaw);
static float station_heading_error(float measured);
static uint8_t station_heading_ready_limit(float tolerance);
static uint8_t station_heading_ready(void);
static float station_step(float error, float limit);
static uint8_t nav_camera_adjust(float x, float y, int speed);
static void nav_leave_station(void);
static float nav_raw_lateral_extra(uint8_t zone,Station from,Station target,uint8_t visits)
{
    if(!NAV_RAW_ROUTE_COMP_ENABLED || !NAV_RAW_LATERAL_COMP_ENABLED || target!=ST_RAW) return 0;
    if(from==ST_TEMP) return NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM;
    if(visits!=0) return 0;
    if(zone==1) return NAV_START1_FIRST_RAW_LATERAL_EXTRA_MM;
    return zone==2 ? NAV_FIRST_RAW_LATERAL_EXTRA_MM:0;
}

static void nav_prepare_arrival(void);
static void nav_go_path(const RouteConfig *config, Station target,
                        uint8_t target_node, const NavLeg *joined,
                        uint8_t consumed_legs);
static void nav_go(const RouteConfig *config, Station target, uint8_t target_node);
static uint8_t nav_join_qr_route(const RouteConfig *config, NavLeg *joined);

/* Nine-node map and shortest-route planning.
 * Planner scratch is private to this module. */

static const NavPoint nav_points[9] = NAV_POINT_INITIALIZER;
/* Bits 0..8: junctions. Bits 9..20: these road midpoints. */
static const uint8_t nav_edges[12][2] = {
    {0,1},{1,2},{3,4},{4,5},{6,7},{7,8},
    {0,3},{1,4},{2,5},{3,6},{4,7},{5,8}
};

NavMission nav_mission;
/* Static scratch avoids using the small embedded stack. */
static uint16_t nav_dist[9][9];
static uint8_t nav_next[9][9];

static uint8_t nav_edge_index(uint8_t a,uint8_t b)
{
    uint8_t i;
    for(i=0;i<NAV_EDGE_COUNT;++i)
        if((nav_edges[i][0]==a && nav_edges[i][1]==b) ||
           (nav_edges[i][0]==b && nav_edges[i][1]==a)) return i;
    return 0xFF;
}
static uint8_t nav_edge_open(uint32_t mask,uint8_t a,uint8_t b)
{
    uint8_t edge=nav_edge_index(a,b);
    if(a>=9 || b>=9 || edge>=12) return 0;
    return !(mask & ((1UL<<a)|(1UL<<b)|(1UL<<(9+edge))));
}
static void nav_floyd(uint32_t mask)
{
    uint8_t i,j,k;
    for(i=0;i<9;++i) for(j=0;j<9;++j)
    {
        nav_dist[i][j]=NAV_INF;nav_next[i][j]=0xFF;
        if(mask & ((1UL<<i)|(1UL<<j))) continue;
        if(i==j) {nav_dist[i][j]=0;nav_next[i][j]=j;}
        else if(nav_edge_open(mask,i,j))
        {
            int dx=nav_points[i].x-nav_points[j].x;
            int dy=nav_points[i].y-nav_points[j].y;
            nav_dist[i][j]=(uint16_t)((dx<0?-dx:dx)+(dy<0?-dy:dy));
            nav_next[i][j]=j;
        }
    }
    for(k=0;k<9;++k) for(i=0;i<9;++i) for(j=0;j<9;++j)
        if(nav_dist[i][k]!=NAV_INF && nav_dist[k][j]!=NAV_INF &&
           (uint32_t)nav_dist[i][k]+nav_dist[k][j]<nav_dist[i][j])
        {
            nav_dist[i][j]=nav_dist[i][k]+nav_dist[k][j];
            nav_next[i][j]=nav_next[i][k];
        }
}
static uint8_t nav_extract(uint8_t from,uint8_t to,NavLeg *leg)
{
    uint8_t next;
    if(!leg || from>=9 || to>=9 || nav_dist[from][to]==NAV_INF) return 0;
    leg->count=0;leg->nodes[leg->count++]=from;
    while(from!=to)
    {
        if(leg->count>=9) return 0;
        next=nav_next[from][to];if(next>=9 || next==from) return 0;
        leg->nodes[leg->count++]=next;from=next;
    }
    return 1;
}
uint8_t nav_prepare_mission(uint8_t zone,uint32_t mask,uint16_t sequence)
{
    const uint8_t stops[7]={5,1,7,3,1,7,3};
    uint8_t i,j,from,to,edge;
    nav_mission.valid=0;nav_mission.cursor=0;
    nav_mission.preview=0;nav_mission.total_mm=0;
    if((zone!=1 && zone!=2) || (mask & ~NAV_MASK_ALL)) return 0;
    nav_floyd(mask);
    from=zone==1?2:8;
    for(i=0;i<NAV_LEG_COUNT;++i)
    {
        to=i<7?stops[i]:(zone==1?2:8);
        if(!nav_extract(from,to,&nav_mission.legs[i])) return 0;
        nav_mission.total_mm+=nav_dist[from][to];
        for(j=0;j<nav_mission.legs[i].count;++j)
        {
            uint8_t node=nav_mission.legs[i].nodes[j];
            nav_mission.preview |= 1UL<<node;
            if(j)
            {
                edge=nav_edge_index(nav_mission.legs[i].nodes[j-1],node);
                nav_mission.preview |= 1UL<<(9+edge);
            }
        }
        from=to;
    }
    nav_mission.mask=mask;nav_mission.zone=zone;
    nav_mission.sequence=sequence;nav_mission.valid=1;
    return 1;
}
static const NavLeg *nav_cached_leg(uint8_t zone,uint32_t mask,uint8_t from,uint8_t to)
{
    const NavLeg *leg;
    if(!nav_mission.valid || nav_mission.zone!=zone || nav_mission.mask!=mask ||
       nav_mission.cursor>=NAV_LEG_COUNT) return 0;
    leg=&nav_mission.legs[nav_mission.cursor];
    if(!leg->count || leg->nodes[0]!=from || leg->nodes[leg->count-1]!=to) return 0;
    return leg;
}
/* ROUTE_GRAPH_TEST_END */

/* PRESTART_TEST_BEGIN: pure state machine, no motion or screen I/O.
 * Replies: 0 edited, 1 ready, 2 no route, 3 freeze request,
 * 4 start committed, 5 timeout/unfreeze, 6 confirm required; 255 no reply.
 */

/* Chassis navigation, turns and station arrivals.
 * Planner scratch is private to this module. */
/* REAL-CAR CALIBRATION GATE. Leave 0 until signs, yaw, start offsets,
 * docking, camera correction recovery and swept footprint are field-tested.
 * A graph route is NOT proof that the physical vehicle can safely execute it.
 */
/* NAV_FIELD_CALIBRATED is selected in robot_build_config.h. */
static const NavPoint nav_node_trims[9] = NAV_TRIM_INITIALIZER;
static const NavPoint nav_start_points[2] = NAV_START_INITIALIZER;
static const float nav_station_yaw[5] = NAV_STATION_YAW_INITIALIZER;
static const float nav_dock_mm[5] = NAV_DOCK_INITIALIZER;
static uint8_t nav_current_node = 2;
static float nav_camera_x = 0, nav_camera_y = 0;
static float nav_heading_target = 0; /* 平移时保持最近一次nav_turn的目标角度。 */
/* Road vectors stay in map coordinates; only chassis commands are reversed. */
static uint8_t nav_road_reversed = 0;
/* Convert map X/Y to chassis forward/lateral exactly once at the boundary.
 * Temp departure uses the same roads with the chassis facing 180 degrees. */

static float nav_trim_x = 0, nav_trim_y = 0;

void nav_set_heading_reference(float heading_deg)
{
    nav_heading_target = heading_deg;
}

static float station_heading_error(float measured);
static uint8_t station_heading_ready(void);
static uint8_t station_heading_ready_limit(float tolerance);

/* NAV_TEMP_RAW_DISTANCE_BEGIN */
static uint8_t nav_raw_longitudinal_leg(const NavLeg *leg,Station from,Station to)
{
    uint8_t index;
    if(NAV_POINT_CALIBRATION_MODE) return 0;
    if(from==ST_RAW && to==ST_ROUGH) {
        /* Apply the shortening on the final longitudinal edge into rough. */
        for(index=leg->count-1;index>0;--index)
            if(nav_points[leg->nodes[index]].y!=nav_points[leg->nodes[index-1]].y)
                return index;
        return 0;
    }
    if(to!=ST_RAW) return 0;
    /* N5 -> N2: apply to this approach regardless of the earlier route. */
    for(index=1;index<leg->count;++index)
        if(leg->nodes[index-1]==4 && leg->nodes[index]==1) return index;
    /* Change only one longitudinal segment even on obstacle detours. */
    for(index=leg->count-1;index>0;--index)
        if(nav_points[leg->nodes[index]].y!=nav_points[leg->nodes[index-1]].y)
            return index;
    return 0;
}

static float nav_raw_longitudinal_extra(Station from,Station to)
{
    if(NAV_POINT_CALIBRATION_MODE) return 0.0f;
    if(from==ST_RAW && to==ST_ROUGH) return NAV_RAW_TO_ROUGH_SHORTEN_MM;
    if(!NAV_RAW_ROUTE_COMP_ENABLED) return 0.0f;
    if(to!=ST_RAW) return 0.0f;
    if(from==ST_TEMP) return -NAV_TEMP_TO_RAW_SHORTEN_MM;
    return NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM;
}

static void nav_road_delta(const NavLeg *leg,uint8_t index,uint8_t shorten,
                           float extra,float *dx,float *dy)
{
    *dx=nav_points[leg->nodes[index]].x-nav_points[leg->nodes[index-1]].x;
    *dy=nav_points[leg->nodes[index]].y-nav_points[leg->nodes[index-1]].y;
    if(index==shorten && *dy!=0.0f) {
        /* Positive extra always points from the junction toward raw,
         * rather than following an arbitrary detour edge's travel sign. */
        float toward_raw=nav_points[1].y-nav_points[4].y;
        float corrected=*dy+(toward_raw<0.0f ? -extra:extra);
        if(corrected * *dy<=0.0f) safe_stop(&match_stats,"NAV DIST ERR");
        *dy=corrected;
    }
}
/* NAV_TEMP_RAW_DISTANCE_END */

static void nav_require_motion(void)
{
    unsigned error=PID_motion_error();
    if(error!=MOTION_OK)
        safe_stop(&match_stats,
            error==MOTION_IMU_STALE ? "NAV IMU STALE":
            error==MOTION_POSITION_FEEDBACK ? "NAV POS NO FB":"NAV POS TIMEOUT");
}

static void nav_world_translate(float x,float y,int speed)
{
    if (x != 0) { PID_car_move_distance(0,-nav_road_direction()*NAV_WORLD_X_SIGN*x,nav_heading_target,speed); nav_require_motion(); }
    if (y != 0) { PID_car_move_distance(-nav_road_direction()*NAV_WORLD_Y_SIGN*y,0,nav_heading_target,speed); nav_require_motion(); }
}

static void nav_start_diagonal(float x,float y)
{
    /* One coordinated two-axis move between the start centre and road node.
     * Heading PID remains active; software startup/braking ramps preserve travel distance. */
    if(x!=0 || y!=0)
        PID_car_move_distance(-nav_road_direction()*NAV_WORLD_Y_SIGN*y,-nav_road_direction()*NAV_WORLD_X_SIGN*x,
                              nav_heading_target,NAV_START_SPEED);
    nav_require_motion();
}

static void nav_compensate_raw_arrival(Station target,float *dx,float *dy)
{
    float length=sqrtf(*dx * *dx + *dy * *dy);
    if(NAV_POINT_CALIBRATION_MODE || !NAV_RAW_ROUTE_COMP_ENABLED || target!=ST_RAW || length<0.01f) return;
    /* Keep the incoming direction even when an obstacle changes the route.
     * This is a terminal distance correction, not a new stop or chassis yaw. */
    *dx+=NAV_RAW_APPROACH_EXTRA_MM * *dx / length;
    *dy+=NAV_RAW_APPROACH_EXTRA_MM * *dy / length;
}

static void nav_undo_node_trim(void)
{
    nav_world_translate(-nav_trim_x,-nav_trim_y,NAV_TRIM_SPEED);
    nav_trim_x=nav_trim_y=0;
}

static void nav_apply_node_trim(uint8_t node)
{
    nav_trim_x=nav_node_trims[node].x;nav_trim_y=nav_node_trims[node].y;
    nav_world_translate(nav_trim_x,nav_trim_y,NAV_TRIM_SPEED);
}

static uint8_t nav_turn_checked(float yaw)
{
    float turn_delta = yaw - nav_heading_target;
    float error;
    float tolerance = fabsf(yaw)<0.5f ? NAV_ROAD_HEADING_TOLERANCE_DEG :
                                      STATION_HEADING_TOLERANCE_DEG;
    uint8_t long_turn;
    char diagnostic[32];
    if (turn_delta > 180.0f) turn_delta -= 360.0f;
    else if (turn_delta < -180.0f) turn_delta += 360.0f;
    nav_heading_target = yaw;
    /* Repeating the target does not prove the chassis stayed at that angle.
     * Check measured yaw before skipping a road departure correction. */
    imu_scan(fAcc, fGyro, fAngle);
    if (fAngle[2] != fAngle[2] || fabsf(fAngle[2])>360.0f)
    { hmi_show_vision_state("IMU INVALID"); return 0; }
    error=station_heading_error(fAngle[2]);
    if (turn_delta > -0.5f && turn_delta < 0.5f) {
        if(fabsf(error)<=tolerance) return 1;
        turn_delta=error;
    }
    /* Visual heading trim can make a nominal half-turn 168..180 degrees.
     * Keep the damped turn profile in that whole range on both visits. */
    /* Framed diagnostic: Jetson logs it without treating it as a command. */
    snprintf(diagnostic,sizeof(diagnostic),"~TURN:%d:%d\n",
             (int)yaw,(int)fAngle[2]);
    Serial_SendString(diagnostic);
    long_turn = fabsf(turn_delta) >= 150.0f;
    mypid.integral = 0;
    if (long_turn)
    {
        /* Seed the half-turn's intended sign before the first IMU sample.
         * At +/-180 the IMU may report either side of the wrap boundary. */
        mypid.error = turn_delta >= 0.0f ?
            (turn_delta < 170.0f ? 170.0f : turn_delta) :
            (turn_delta > -170.0f ? -170.0f : turn_delta);
        mypid.lastError = mypid.error;
        PID_move(0, 0, 0, 2000, yaw, 5);
    }
    else
    {
        /* Seed the new heading error before the first derivative calculation.
         * Carrying the preceding translation's error produces a target-step
         * kick when the chassis switches from travelling to turning. */
        mypid.error = error;
        mypid.lastError = error;
        PID_move(0, 0, 0, 2000, yaw, 0);
    }
    /* Retry only when the measured heading still exceeds the station tolerance. */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    delay_ms1(50);
    imu_scan(fAcc, fGyro, fAngle);
    error = station_heading_error(fAngle[2]);
    if (fabsf(error) > tolerance)
        PID_move(0, 0, 0, 2000, yaw, long_turn ? 6 : 3);
    return station_heading_ready_limit(tolerance);
}

static void nav_turn(float yaw)
{
    if(!nav_turn_checked(yaw)) safe_stop(&match_stats,"TURN NOT READY");
}

/* Returning to the start zone keeps the road heading and body-frame sign.
 * The final diagonal connector must use that same frame. */
static void nav_face_arrival(Station target)
{
    if(target==ST_START) return;
    nav_turn(nav_station_yaw[target]);
    nav_road_reversed=0;
}

static float station_heading_error(float measured)
{
    float error = nav_heading_target - measured;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return error;
}

static uint8_t station_heading_ready_limit(float tolerance)
{
    uint8_t attempt, sample, stable;
    for (attempt = 0; attempt < 3; ++attempt)
    {
        stable = 0;
        for (sample = 0; sample < 5; ++sample)
        {
            float error;
            imu_scan(fAcc, fGyro, fAngle);
            if (fAngle[2] != fAngle[2] || fabsf(fAngle[2]) > 360.0f)
            { hmi_show_vision_state("IMU INVALID"); return 0; }
            error = station_heading_error(fAngle[2]);
            if (fabsf(error) > 15.0f)
            { hmi_show_vision_state("YAW TOO FAR"); return 0; }
            if (fabsf(error) <= tolerance)
            {
                if (++stable >= 3) return 1;
            }
            else stable = 0;
            delay_ms1(50);
        }
        if (attempt < 2)
        {
            ++station_heading_corrections;
            PID_move(0, 0, 0, 650, nav_heading_target, 7);
            USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
            delay_ms1(50);
        }
    }
    hmi_show_vision_state("YAW NOT READY");
    return 0;
}

static uint8_t station_heading_ready(void)
{
    return station_heading_ready_limit(STATION_HEADING_TOLERANCE_DEG);
}

static float station_step(float error, float limit)
{
    if (error > limit) return limit;
    if (error < -limit) return -limit;
    return error;
}



static uint8_t station_search_distance(float *distance,uint8_t *vertical)
{
    uint8_t i;
    unsigned tenths=0;
    if(!vision_position_valid() || Serial_RxPacket[8]!='3' ||
       (Serial_RxPacket[9]!='S' && Serial_RxPacket[9]!='V') ||
       (Serial_RxPacket[10]!='+' && Serial_RxPacket[10]!='-')) return 0;
    for(i=11;i<15;i++) {
        if(Serial_RxPacket[i]<'0' || Serial_RxPacket[i]>'9') return 0;
        tenths=tenths*10+(Serial_RxPacket[i]-'0');
    }
    *vertical=Serial_RxPacket[9]=='V';
    *distance=(Serial_RxPacket[10]=='-' ? -1.0f:1.0f)*tenths/10.0f;
    return fabsf(*distance)>0;
}


void raw_request_first(uint8_t batch)
{
    if(raw_prefetched_batch==batch) return;
    if(!task_plan_ready) {
        if(!Serial_GetRxMessage(SERIAL_MSG_TASK)) return;
        if(!parse_task_plan(&task_plan)) safe_stop(&match_stats,"TASK INVALID");
        task_plan_ready=1;
        qr_request_inflight=0;
    }
    Serial_ClearRxPacket();
#if RAW_COLOR_FIRST_ENABLED
    raw_pending_request(raw_colour_mask(task_plan.color_order[batch]));
#else
    Serial_SendByte((uint8_t)('j'+3U*batch));
#endif
    raw_prefetched_batch=batch;
    hmi_show_vision_state("RAW LOCATING");
}

static Station nav_arrival_target;
static uint8_t nav_arm_prepared;

static void nav_prepare_arrival(void)
{
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    float yaw;
    if(nav_arm_prepared || tray_clearance_pending ||
       (nav_arrival_target!=ST_RAW && nav_arrival_target!=ST_ROUGH &&
        nav_arrival_target!=ST_TEMP)) return;
    yaw=nav_arrival_target==ST_RAW ? YAW_RAW_CENTER_ANGLE_DEG :
                                   YAW_PROCESS_CENTER_ANGLE_DEG;
    set_yuantai_Angle(yaw,900.0f);
    if(nav_arrival_target==ST_RAW) {
        /* Preparation needs no colour/task reply. Keep the lift at zero
         * and extend the slide while the camera/arm turns toward raw. */
        move_all1(40.0f,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,yaw,13);
    }
    if(nav_arrival_target==ST_ROUGH || nav_arrival_target==ST_TEMP)
        move_all1(STATION_DETECT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,
                  ARM_LIFT_SPEED_RPM,200,yaw,13);
    if(nav_arrival_target==ST_RAW || nav_arrival_target==ST_TEMP)
        Serial_SendByte('p');
    nav_arm_prepared=1;
#endif
}

/* Called only after the last workpiece is released and the arm has
 * retracted to slide 10 mm / lift 0. Retreat from the fixture first;
 * the arm's home yaw can finish while the chassis departs. */
void nav_depart_after_last_piece(void)
{
    uint16_t waited = 0;
    if (tray_clearance_pending) return; /* Departure starts in nav_go_path. */
    set_yuantai_Angle(YAW_HOME_ANGLE_DEG, 900.0f);
    nav_leave_station();
    while (!yuantai_motion_done() && waited < 1500)
    { delay_ms1(20); waited += 20; }
    if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
    nav_departed_early = 1;
}

/* The final grasp must clear the workpieces before yawing toward the tray.
 * In particular, the old all-axis command could start yaw at full extension. */

/* This callback runs inside the first timed route leg. The arm is already
 * folded before departure; the final tray destination remains selected. */

/* NAV_LATERAL_ROUTE_BEGIN */
/* Offset the last lateral road leg so the following approach stays straight.
 * A route with no lateral leg carries the offset in its final two-axis move. */
static uint8_t nav_raw_lateral_leg(const NavLeg *leg,float extra)
{
    uint8_t index;
    if(extra==0 || leg->count<2) return 0;
    for(index=leg->count-1;index>0;--index)
        if(nav_points[leg->nodes[index]].x!=nav_points[leg->nodes[index-1]].x)
            return index;
    return leg->count-1;
}
static void nav_travel_delta(const NavLeg *leg,uint8_t index,uint8_t longitudinal_leg,
                            float longitudinal_extra,uint8_t lateral_leg,float lateral_extra,
                            float *dx,float *dy)
{
    nav_road_delta(leg,index,longitudinal_leg,longitudinal_extra,dx,dy);
    if(index==lateral_leg) *dx+=lateral_extra;
    /* Shorten only the incoming edge of an actual right-angle turn at N5.
     * The following edge retains its configured vector; do not add it back. */
    if(index+1<leg->count && leg->nodes[index]==4) {
        float ax=nav_points[leg->nodes[index]].x-nav_points[leg->nodes[index-1]].x;
        float ay=nav_points[leg->nodes[index]].y-nav_points[leg->nodes[index-1]].y;
        float bx=nav_points[leg->nodes[index+1]].x-nav_points[leg->nodes[index]].x;
        float by=nav_points[leg->nodes[index+1]].y-nav_points[leg->nodes[index]].y;
        if((ax!=0 && ay==0 && bx==0 && by!=0) ||
           (ay!=0 && ax==0 && by==0 && bx!=0)) {
            float length=sqrtf(*dx * *dx + *dy * *dy);
            if(length<=NAV_CENTER_TURN_APPROACH_SHORTEN_MM)
                safe_stop(&match_stats,"NAV DIST ERR");
            *dx*=1.0f-NAV_CENTER_TURN_APPROACH_SHORTEN_MM/length;
            *dy*=1.0f-NAV_CENTER_TURN_APPROACH_SHORTEN_MM/length;
        }
    }
}
/* NAV_LATERAL_ROUTE_END */

static void nav_go_path(const RouteConfig *config, Station target,
                        uint8_t target_node, const NavLeg *joined,
                        uint8_t consumed_legs)
{
    const NavLeg *leg;
    uint8_t i,j,k,shorten,center_corner=0,qr_vertex=0;
    float longitudinal_extra,lateral_extra=0;
    uint8_t lateral_leg;
    const char *stages[5]={"RETURN","TO QR","TO RAW","TO ROUGH","TO TEMP"};
    hmi_show_stats(&match_stats,stages[target]);
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    leg = joined ? joined : nav_cached_leg(config->start_zone,
                                          config->obstacle_mask,
                                          nav_current_node, target_node);
    if (!config->locked || !leg || !leg->count ||
        leg->nodes[0] != nav_current_node ||
        leg->nodes[leg->count-1] != target_node ||
        nav_mission.cursor + consumed_legs > NAV_LEG_COUNT)
        safe_stop(&match_stats, "PLAN INVALID");
    for(k=1;k+1<leg->count;++k)
        if(leg->nodes[k]==4) { center_corner=k; break; }
    shorten=nav_raw_longitudinal_leg(leg,current_station,target);
    longitudinal_extra=nav_raw_longitudinal_extra(current_station,target);
#if !BASIC_MOTION_ONLY
    lateral_extra=nav_raw_lateral_extra(config->start_zone,current_station,target,raw_visit_count);
#endif
    lateral_leg=nav_raw_lateral_leg(leg,lateral_extra);
    if (tray_clearance_pending) PID_set_overlap_work(finish_empty_tray_clearance);
    nav_arrival_target=target;
    nav_arm_prepared=0;
    nav_road_reversed=NAV_TEMP_REVERSE_DEPARTURE_ENABLED && current_station==ST_TEMP;
    if(target==ST_RAW) {
        char diagnostic[64];
        unsigned used;
        snprintf(diagnostic,sizeof(diagnostic),"~RAWCOMP:mask=%lu,visit=%u,lat=%d,leg=%u,rev=%u\n",
                 (unsigned long)config->obstacle_mask,(unsigned)raw_visit_count+1,
                 (int)lateral_extra,(unsigned)lateral_leg,(unsigned)nav_road_reversed);
        Serial_SendString(diagnostic);
        used=(unsigned)snprintf(diagnostic,sizeof(diagnostic),"~RAWPATH:");
        for(k=0;k<leg->count;++k)
            used+=(unsigned)snprintf(diagnostic+used,sizeof(diagnostic)-used,
                                    "%u%s",(unsigned)leg->nodes[k]+1,
                                    k+1==leg->count ? "\n":",");
        Serial_SendString(diagnostic);
    }
    /* QR is already docked at road yaw 0 without visual/dock translations.
     * Two redundant nav_turn(0) calls otherwise hold still for about 8 seconds.
     * Translation PID still maintains yaw; other departures keep alignment. */
    if (!(current_station == ST_QR && nav_heading_target == 0 &&
          nav_camera_x == 0 && nav_camera_y == 0 && nav_dock_mm[ST_QR] == 0))
    {
        if (current_station != ST_START && !nav_departed_early)
            nav_leave_station();
        if(!nav_road_reversed) nav_turn(0);
    }
    nav_departed_early = 0;
    if(target==ST_QR || (current_station==ST_START && joined)) {
        for(k=1;k<leg->count;k++) if(leg->nodes[k]==5) { qr_vertex=k;break; }
    }
    if(current_station==ST_QR && target==ST_RAW)
        qr_vertex=NAV_QR_AT_START_VERTEX;
    i = 1;
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
    {
        RoutePathPoint points[ROUTE_PATH_MAX_POINTS];
        uint8_t eligible=leg->count>=2;
        for(k=0;k<leg->count;++k) {
            uint8_t node=leg->nodes[k];
            if(k==0) {
                points[k].x=-nav_road_direction()*NAV_WORLD_Y_SIGN*nav_points[node].y;
                points[k].y=-nav_road_direction()*NAV_WORLD_X_SIGN*nav_points[node].x;
            } else {
                float dx,dy;
                nav_travel_delta(leg,k,shorten,longitudinal_extra,lateral_leg,lateral_extra,&dx,&dy);
                /* Accumulate vectors so shortening Y cannot tilt the next
                 * lateral segment or change its commanded X distance. */
                points[k].x=points[k-1].x-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
                points[k].y=points[k-1].y-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
            }
            if(nav_node_trims[node].x!=0 || nav_node_trims[node].y!=0)
                eligible=0;
        }
        if(eligible) {
            float dx=points[leg->count-1].x-points[leg->count-2].x;
            float dy=points[leg->count-1].y-points[leg->count-2].y;
            nav_compensate_raw_arrival(target,&dx,&dy);
            points[leg->count-1].x=points[leg->count-2].x+dx;
            points[leg->count-1].y=points[leg->count-2].y+dy;
        }
        /* Oct 3 road geometry and integrated startup/braking ramps.
         * Reversals use the original fallback. */
        if(eligible) PID_set_scan_vertex(qr_vertex);
        if(eligible && PID_car_move_path_with_corner(points,leg->count,
                  NAV_CURVE_RADIUS_MM,nav_heading_target,NAV_ROUTE_SPEED,center_corner,
                  0,
                  nav_prepare_arrival)) {
            for(k=1;k<leg->count;++k) {
                uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
                snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=9227",(unsigned)edge+12);
                hmi_command(tjcstr);
            }
            nav_current_node=leg->nodes[leg->count-1];
            i=leg->count;
        }
    }
#endif
    nav_require_motion();
    while (i < leg->count)
    {
        float dx,dy;
        unsigned segment_scan=0;
        float segment_speed=NAV_ROUTE_SPEED;
        /* Incoming QR edge ends at local vertex 1; departing QR starts at 0. */
        if(qr_vertex && i==qr_vertex) segment_scan=1;
        else if(qr_vertex && ((qr_vertex==NAV_QR_AT_START_VERTEX && i==1) ||
                              i==qr_vertex+1)) segment_scan=NAV_QR_AT_START_VERTEX;
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        float curve_dx = 0.0f, curve_dy = 0.0f;
        uint8_t curved = 0,slow_corner = 0;
#endif
        /* 连续同方向的前后直行或横向平移合并为一次运动。 */
        j = i;
        nav_travel_delta(leg,i,shorten,longitudinal_extra,lateral_leg,lateral_extra,&dx,&dy);
        nav_undo_node_trim();
        while (!NAV_POINT_CALIBRATION_MODE && j + 1 < leg->count)
        {
            if(qr_vertex && (j==qr_vertex || j+1==qr_vertex)) break;
            float next_dx,next_dy;
            nav_travel_delta(leg,j+1,shorten,longitudinal_extra,lateral_leg,lateral_extra,&next_dx,&next_dy);
            if ((dx != 0 && next_dx != 0 && ((dx > 0) == (next_dx > 0))) ||
                (dy != 0 && next_dy != 0 && ((dy > 0) == (next_dy > 0))))
            {
                dx += next_dx;
                dy += next_dy;
                ++j;
            }
            else break;
        }
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        /* Join only orthogonal, untrimmed road legs. The node remains inside
         * the union of both 400 mm lanes throughout the 80 mm radius bend. */
        if (j + 1 < leg->count &&
            !(qr_vertex && (j==qr_vertex || j+1==qr_vertex)) &&
            nav_node_trims[leg->nodes[j]].x == 0 &&
            nav_node_trims[leg->nodes[j]].y == 0)
        {
            float next_dx,next_dy;
            nav_travel_delta(leg,j+1,shorten,longitudinal_extra,lateral_leg,lateral_extra,&next_dx,&next_dy);
            if ((dx != 0 && next_dy != 0 && next_dx == 0) ||
                (dy != 0 && next_dx != 0 && next_dy == 0))
            {
                uint8_t end = j + 1;
                curve_dx = next_dx;
                curve_dy = next_dy;
                while (end + 1 < leg->count)
                {
                    float more_dx,more_dy;
                    nav_travel_delta(leg,end+1,shorten,longitudinal_extra,lateral_leg,lateral_extra,&more_dx,&more_dy);
                    if ((curve_dx != 0 && more_dx != 0 &&
                         ((curve_dx > 0) == (more_dx > 0))) ||
                        (curve_dy != 0 && more_dy != 0 &&
                         ((curve_dy > 0) == (more_dy > 0))))
                    {
                        curve_dx += more_dx;
                        curve_dy += more_dy;
                        ++end;
                    }
                    else break;
                }
                /* Reserve an interior QR corner for the next curve rather
                 * than using its incoming leg to finish the previous curve. */
                if (!(joined && end + 1 < leg->count && leg->nodes[end] == 5) &&
                    sqrtf(dx*dx + dy*dy) >= 2.0f * NAV_CURVE_RADIUS_MM &&
                    sqrtf(curve_dx*curve_dx + curve_dy*curve_dy) >=
                        2.0f * NAV_CURVE_RADIUS_MM)
                {
                    slow_corner = leg->nodes[j]==4 ? 1:0;
                    j = end;
                    curved = 1;
                }
            }
        }
#endif
        for (k = i; k <= j; ++k)
        {
            uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
            snprintf(tjcstr,sizeof(tjcstr),"N%u>N%u",(unsigned)leg->nodes[k-1]+1,(unsigned)leg->nodes[k]+1);
            hmi_set_text("t3",tjcstr);
            snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=1183",(unsigned)edge+12);hmi_command(tjcstr);
        }
        if(j+1==leg->count) {
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
            if(curved) nav_compensate_raw_arrival(target,&curve_dx,&curve_dy);
            else
#endif
                nav_compensate_raw_arrival(target,&dx,&dy);
            PID_set_arrival_work(nav_prepare_arrival,900);
        }
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        if (curved)
        {
            RoutePathPoint corner_points[3];
            corner_points[0].x=corner_points[0].y=0;
            corner_points[1].x=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
            corner_points[1].y=-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
            corner_points[2].x=corner_points[1].x-nav_road_direction()*NAV_WORLD_Y_SIGN*curve_dy;
            corner_points[2].y=corner_points[1].y-nav_road_direction()*NAV_WORLD_X_SIGN*curve_dx;
            PID_set_scan_vertex(segment_scan);
            if (!PID_car_move_path_with_corner(corner_points,3,NAV_CURVE_RADIUS_MM,
                    nav_heading_target,segment_speed,
                    slow_corner,0,
                    j+1==leg->count ? nav_prepare_arrival:0))
                { nav_require_motion(); safe_stop(&match_stats, "CURVE INVALID"); }
        }
        else
#endif
        if (segment_scan && (dx!=0 || dy!=0)) {
            RoutePathPoint scan_points[2];
            scan_points[0].x=scan_points[0].y=0;
            scan_points[1].x=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy;
            scan_points[1].y=-nav_road_direction()*NAV_WORLD_X_SIGN*dx;
            PID_set_scan_vertex(segment_scan);
            if(!PID_car_move_path_with_corner(scan_points,2,0,nav_heading_target,
                    segment_speed,0,0,j+1==leg->count ? nav_prepare_arrival:0))
                { nav_require_motion(); safe_stop(&match_stats,"SCAN PATH INVALID"); }
        }
        else if (dx != 0 || dy != 0)
            PID_car_move_distance_with_work(-nav_road_direction()*NAV_WORLD_Y_SIGN * dy,
                                             -nav_road_direction()*NAV_WORLD_X_SIGN * dx,
                                             nav_heading_target,
                                             segment_speed,
                                             0);
        nav_require_motion();
        for (k = i; k <= j; ++k)
        {
            uint8_t edge=nav_edge_index(leg->nodes[k-1],leg->nodes[k]);
            snprintf(tjcstr,sizeof(tjcstr),"b%u.bco=9227",(unsigned)edge+12);hmi_command(tjcstr);
        }
        nav_current_node = leg->nodes[j];
#if NAV_POINT_CALIBRATION_MODE
        nav_apply_node_trim(nav_current_node);
        nav_point_calibration_pause(nav_current_node);
#endif
        i = j + 1;
    }
    nav_mission.cursor += consumed_legs;
    current_station = target;
#if !NAV_POINT_CALIBRATION_MODE
    nav_apply_node_trim(target_node);
#if !BASIC_MOTION_ONLY
    if (target == ST_RAW || target == ST_ROUGH || target == ST_TEMP)
    {
        /* Every preceding station leaves slide 10/lift 0/home yaw; the first
         * QR-to-raw trip starts at slide/lift 0 and home yaw. Start the folded
         * arm's station yaw before the chassis' final IMU-controlled turn. */
        /* Open/settle the shared camera while the chassis finishes docking.
         * Position requests still wait until both chassis and yaw are still. */
        nav_prepare_arrival();
    }
#endif
#if !BASIC_MOTION_ONLY
    /* A purely lateral approach has no longitudinal edge to extend.
     * Apply its raw offset once here, in the same fixed map direction. */
    if(target==ST_RAW && shorten==0 && longitudinal_extra!=0.0f)
        nav_world_translate(0,nav_points[1].y<nav_points[4].y ?
                               -longitudinal_extra:longitudinal_extra,NAV_TRIM_SPEED);
#endif
    nav_face_arrival(target);
    if (target != ST_START) PID_car_move_distance(-nav_dock_mm[target], 0, nav_heading_target, NAV_DOCK_SPEED);
    nav_require_motion();
#if !BASIC_MOTION_ONLY
    if (target == ST_RAW || target == ST_ROUGH || target == ST_TEMP)
    {
        uint16_t waited = 0;
        /* The camera must finish turning before a raw-area coordinate
         * request; a frame taken during yaw would be geometrically stale. */
        while (!yuantai_motion_done() && waited < 1500)
        {
            delay_ms1(20);
            waited += 20;
        }
        if (!yuantai_motion_done()) safe_stop(&match_stats, "ARM YAW TIMEOUT");
        /* Docking and camera yaw are both complete: request the first image
         * immediately, before the next station routine runs. */
        if (target == ST_RAW)
        {
            uint8_t batch = raw_visit_count++;
            /* Camera is stable: request now, while slide preparation finishes.
             * A completed QR reply is parsed before a position can replace it. */
            raw_request_first(batch);
            arm_wait_push();
        }
        else if (target == ST_TEMP)
        {
            uint8_t command;
            arm_wait_push(); /* New frames require the camera/slide to be still. */
            command = temp_visit_count++ == 0 ? '7' : '9';
            Serial_ClearRxPacket();
            Serial_SendByte(command);
            station_prefetched_command = command;
            station_prefetched_corrections = station_heading_corrections;
        }
    }
#endif
#endif
}

static void nav_go(const RouteConfig *config, Station target, uint8_t target_node)
{
    nav_go_path(config,target,target_node,0,1);
}

/* Join approved legs for a straight QR crossing or an enabled 90-degree
 * curve. A reversal still needs a stop. Preserve the planned graph edges. */
static uint8_t nav_join_qr_route(const RouteConfig *config, NavLeg *joined)
{
    const NavLeg *approach;
    const NavLeg *departure;
    NavPoint before, qr, after;
    int32_t in_x,in_y,out_x,out_y,dot,cross;
    uint8_t i;
    if (!config->locked || !nav_mission.valid || nav_mission.cursor != 0 ||
        nav_mission.zone != config->start_zone ||
        nav_mission.mask != config->obstacle_mask ||
        nav_dock_mm[ST_QR] != 0 ||
        nav_node_trims[5].x != 0 || nav_node_trims[5].y != 0)
        return 0;
    approach = &nav_mission.legs[0];
    departure = &nav_mission.legs[1];
    if (approach->count < 2 || departure->count < 2 ||
        approach->nodes[0] != nav_current_node ||
        approach->nodes[approach->count-1] != 5 ||
        departure->nodes[0] != 5 || departure->nodes[departure->count-1] != 1 ||
        approach->count + departure->count - 1 > 9)
        return 0;
    before = nav_points[approach->nodes[approach->count-2]];
    qr = nav_points[5];
    after = nav_points[departure->nodes[1]];
    in_x=qr.x-before.x; in_y=qr.y-before.y;
    out_x=after.x-qr.x; out_y=after.y-qr.y;
    dot=in_x*out_x+in_y*out_y;
    cross=in_x*out_y-in_y*out_x;
    if (!(cross == 0 && dot > 0))
    {
#if NAV_CURVE_ENABLED && !NAV_POINT_CALIBRATION_MODE
        if (dot != 0 || cross == 0 ||
            in_x*in_x+in_y*in_y < 4.0f*NAV_CURVE_RADIUS_MM*NAV_CURVE_RADIUS_MM ||
            out_x*out_x+out_y*out_y < 4.0f*NAV_CURVE_RADIUS_MM*NAV_CURVE_RADIUS_MM)
            return 0;
#else
        return 0;
#endif
    }
    joined->count = approach->count + departure->count - 1;
    for (i=0;i<approach->count;++i) joined->nodes[i]=approach->nodes[i];
    for (i=1;i<departure->count;++i)
        joined->nodes[approach->count+i-1]=departure->nodes[i];
    return 1;
}

uint8_t navigate_start_to_qr(const RouteConfig *config)
{
    NavLeg joined;
    /* Nominal start centre (2250,150)/(2250,2250); field calibration required. */
    hmi_show_stats(&match_stats,"TO QR");
    nav_current_node = config->start_zone == 1 ? 2 : 8;
    if (!NAV_FIELD_CALIBRATED) safe_stop(&match_stats, "CAL NEEDED");
    nav_turn(0);
    /* PID starts chassis control before running this foreground arm work. */
    PID_set_overlap_work(start_projection_restore);
    nav_start_diagonal(nav_points[nav_current_node].x-nav_start_points[config->start_zone-1].x,
                       nav_points[nav_current_node].y-nav_start_points[config->start_zone-1].y);
#if NAV_POINT_CALIBRATION_MODE
    nav_apply_node_trim(nav_current_node);
    nav_point_calibration_pause(nav_current_node);
#endif
    /* Scan video throughout the approach to the QR waypoint. */
#if !BASIC_MOTION_ONLY
    Serial_SendByte('q');
#if !NAV_POINT_CALIBRATION_MODE
    if (nav_join_qr_route(config,&joined))
    {
        /* Jetson can decode the video window as the vehicle crosses QR.
         * Request the first valid task before passing the board. */
        Serial_ClearRxPacket();
        Serial_SendByte('1');
        qr_request_inflight = 1;
        hmi_show_stats(&match_stats,"QR SCANNING");
        nav_go_path(config,ST_RAW,1,&joined,2);
        return 1;
    }
#endif
#endif
    nav_go(config, ST_QR, 5);
    return 0;
}
void raw_prefetch_first(uint8_t batch)
{
    /* Navigation already started the 40 mm approach independently of QR.
     * Finish any pending approach without restarting either moving axis. */
    /* The first visit requests colour after QR is parsed; later visits prefetch. */
    if (raw_prefetched_batch != batch) safe_stop(&match_stats, "RAW PREFETCH");
    move_all(40.0f, ARM_PUSH_SPEED_RPM, 200, 0, ARM_LIFT_SPEED_RPM, 200,
             YAW_RAW_CENTER_ANGLE_DEG, 13);
}
uint8_t raw_take_prefetched_first(uint8_t batch)
{
    uint8_t ready = raw_prefetched_batch == batch;
    raw_prefetched_batch = 0xff;
    return ready;
}
void navigate_qr_to_raw(const RouteConfig *config)
{
    nav_go(config, ST_RAW, 1);
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    if (task_plan_ready) raw_prefetch_first(0);
#endif
}
void navigate_raw_to_rough(const RouteConfig *config) { nav_go(config, ST_ROUGH, 7); }
void navigate_rough_to_temp(const RouteConfig *config) { nav_go(config, ST_TEMP, 3); }
void navigate_temp_to_raw(const RouteConfig *config)
{
    nav_go(config, ST_RAW, 1);
#if !BASIC_MOTION_ONLY && !NAV_POINT_CALIBRATION_MODE
    raw_prefetch_first(1);
#endif
}
void navigate_temp_to_start(const RouteConfig *config)
{
    float dx,dy,forward,lateral;
    nav_go(config, ST_START, config->start_zone == 1 ? 2 : 8);
    nav_undo_node_trim();
    dx=nav_start_points[config->start_zone-1].x-nav_points[nav_current_node].x;
    dy=nav_start_points[config->start_zone-1].y-nav_points[nav_current_node].y;
    /* Convert the nominal entry first, then add body-relative corrections.
     * The extra forward/left distances must not flip on reverse departures. */
    forward=-nav_road_direction()*NAV_WORLD_Y_SIGN*dy+NAV_PARK_FORWARD_EXTRA_MM;
    lateral=-nav_road_direction()*NAV_WORLD_X_SIGN*dx-NAV_PARK_LEFT_EXTRA_MM;
    PID_car_move_distance(forward,lateral,nav_heading_target,NAV_START_SPEED);
    nav_require_motion();
    nav_road_reversed=0; /* Clear only after entering the start zone. */
}

/* Station line, coarse and fine positioning retries.
 * Planner scratch is private to this module. */
uint8_t align_station_once(uint8_t coarse_command, uint8_t fine_command)
{
    float coarse_x, coarse_y, coarse_move_x, coarse_move_y;
    float fine_x, fine_y, fine_move_x, fine_move_y;
    float gain_x, gain_y;
    float retry_total_x = 0.0f, retry_total_y = 0.0f;
    uint8_t fine_retry = 0,coarse_ready=0;
    float coarse_heading, coarse_camera_x, coarse_camera_y;
    uint8_t coarse_corrections;
    if (!station_acquire_position(coarse_command,&coarse_ready)) return 0;
    /* The Jetson validates two consecutive ring centres per response. */
    if (!coarse_ready && !wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
    if (Serial_RxPacket[8] == '4') { hmi_show_vision_state("COARSE FAIL"); return 0; }
    hmi_show_vision_point("C");
    station_decode_offset(0, &coarse_x, &coarse_y);
    coarse_move_x = station_one_pass_command(coarse_x,
        STATION_INITIAL_MOTION_GAIN, STATION_COARSE_TOLERANCE_MM,
        STATION_COARSE_STEP_MM);
    coarse_move_y = station_one_pass_command(coarse_y,
        STATION_INITIAL_MOTION_GAIN, STATION_COARSE_TOLERANCE_MM,
        STATION_COARSE_STEP_MM);
    if (!nav_camera_adjust(coarse_move_x, coarse_move_y, NAV_COARSE_ALIGN_SPEED)) return 0;
    coarse_heading=nav_heading_target;
    coarse_camera_x=nav_camera_x; coarse_camera_y=nav_camera_y;
    coarse_corrections=station_heading_corrections;
    /* Fine positioning uses a fresh native centre after coarse movement.
     * Visual line angles never change the IMU heading target. */
    gain_x=gain_y=STATION_INITIAL_MOTION_GAIN;
    while(1) {
        uint8_t corrections;
        if(!wait_serial_message(fine_command,SERIAL_MSG_POSITION,VISION_TIMEOUT_MS)) return 0;
        if(Serial_RxPacket[8]=='4') {hmi_show_vision_state("FINE CHECK FAIL");return 0;}
        hmi_show_vision_point("F");
        station_decode_offset(1, &fine_x, &fine_y);
        fine_x=station_fine_x_mm(fine_x); fine_y=station_fine_y_mm(fine_y);
        if(fabsf(fine_x)<=STATION_FINE_TOLERANCE_MM &&
           fabsf(fine_y)<=STATION_FINE_TOLERANCE_MM) {
            corrections=station_heading_corrections;
            if(!station_heading_ready()) return 0;
            if(station_heading_corrections==corrections) return 1;
            if(fine_retry>=STATION_FINE_RETRY_MAX) return 0;
            ++fine_retry;continue; /* Gyro trim also requires a fresh fine frame. */
        }
        if(fine_retry>=STATION_FINE_RETRY_MAX) {hmi_show_vision_state("FINE LIMIT");return 0;}
        if(fine_retry==0 && fabsf(nav_heading_target-coarse_heading)<=0.01f &&
           station_heading_corrections==coarse_corrections &&
           nav_camera_x==coarse_camera_x && nav_camera_y==coarse_camera_y) {
            gain_x=station_one_pass_gain(coarse_x,fine_x,coarse_move_x);
            gain_y=station_one_pass_gain(coarse_y,fine_y,coarse_move_y);
            if(gain_x==0 || gain_y==0) {hmi_show_vision_state("COARSE DIVERGE");return 0;}
        }
        fine_move_x=station_one_pass_command(fine_x,gain_x,STATION_FINE_TOLERANCE_MM,
                                  fine_retry ? STATION_FINE_RETRY_STEP_MM:STATION_FINE_STEP_MM);
        fine_move_y=station_one_pass_command(fine_y,gain_y,STATION_FINE_TOLERANCE_MM,
                                  fine_retry ? STATION_FINE_RETRY_STEP_MM:STATION_FINE_STEP_MM);
        fine_move_x=station_step(fine_move_x,fmaxf(0,STATION_FINE_RETRY_TOTAL_MM-retry_total_x));
        fine_move_y=station_step(fine_move_y,fmaxf(0,STATION_FINE_RETRY_TOTAL_MM-retry_total_y));
        if(fine_move_x==0 && fine_move_y==0) {hmi_show_vision_state("FINE LIMIT");return 0;}
        retry_total_x+=fabsf(fine_move_x);retry_total_y+=fabsf(fine_move_y);
        if(!nav_camera_adjust(fine_move_x,fine_move_y,NAV_FINE_ALIGN_SPEED)) return 0;
        ++fine_retry;
    }
}

/* ALIGN_STATION_RETRY_BEGIN */
uint8_t align_station(uint8_t coarse_command, uint8_t fine_command)
{
    uint8_t attempt;
    move_all(STATION_DETECT_PUSH_MM,ARM_PUSH_SPEED_RPM,200,0,ARM_LIFT_SPEED_RPM,200,
             YAW_PROCESS_CENTER_ANGLE_DEG,13);
    /* One initial round plus one complete retry. Each round reacquires the
     * ring line, coarse centre and fine centre at the car's current pose.
     * Do not restore the old pose or reuse the preceding round's gain. */
    for(attempt=0;attempt<2;++attempt) {
        if(attempt) hmi_show_vision_state("ALIGN RETRY");
        if(align_station_once(coarse_command,fine_command)) return 1;
    }
    /* User-selected continuation: this is a skipped alignment, not proof
     * of alignment success. Caller proceeds with its configured grab/place. */
    hmi_show_vision_state("ALIGN SKIP GO");
    return 1;
}
/* ALIGN_STATION_RETRY_END */

static float nav_road_direction(void) { return nav_road_reversed ? -1.0f:1.0f; }

static uint8_t station_acquire_position(uint8_t coarse_command,uint8_t *position_ready)
{
    uint8_t round, searches[2] = {0,0}, retreated = 0;
    *position_ready=0;
    for (round = 0; round < 10; ++round)
    {
        if (!station_heading_ready()) return 0;
        if (station_heading_corrections != station_prefetched_corrections)
            station_prefetched_command = 0;
        if (!wait_serial_message(coarse_command, SERIAL_MSG_POSITION, VISION_TIMEOUT_MS)) return 0;
        if (Serial_RxPacket[8] == '4') {
            if(NAV_STATION_NO_RING_RETREAT_ENABLED && Serial_RxPacket[9]=='N' && !retreated) {
                retreated=1;
                hmi_show_vision_state("NO RING RETREAT");
                if(!nav_camera_adjust(0,-NAV_STATION_NO_RING_RETREAT_MM,NAV_COARSE_ALIGN_SPEED)) return 0;
                continue; /* Fresh observation after movement, never stale alignment. */
            }
            hmi_show_vision_state("LINE NOT FOUND"); return 0;
        }
        if(Serial_RxPacket[8]=='3') {
            float search;
            uint8_t vertical;
            if(!station_search_distance(&search,&vertical)) {
                hmi_show_vision_state("SEARCH DATA ERR"); return 0;
            }
            if(++searches[vertical]>STATION_PAIR_SEARCH_MAX) {
                hmi_show_vision_state("SEARCH LIMIT"); return 0;
            }
            search=station_step(search,STATION_PAIR_SEARCH_STEP_MM);
            hmi_show_vision_state(vertical ? "SEARCH VERTICAL":
                                  (search>0 ? "SEARCH RIGHT":"SEARCH LEFT"));
            if(!nav_camera_adjust(vertical?0:search,vertical?search:0,NAV_COARSE_ALIGN_SPEED)) return 0;
            continue; /* Re-detect three rings before line/coarse alignment. */
        }
        if (Serial_RxPacket[9] != 'A')
        { hmi_show_vision_state("LINE VIS VERSION"); return 0; }
        /* Three-ring geometry supplies XY only. Keep the nominal IMU
         * heading even when the camera is installed at an angle. */
        *position_ready=1;
        return 1;
    }
    hmi_show_vision_state("LINE NOT READY");
    return 0;
}

static uint8_t nav_camera_adjust(float x, float y, int speed)
{
    if (x == 0.0f && y == 0.0f) return 1;
    if (!station_heading_ready()) return 0;
    /* Restore the stable station move: stage four relative step targets,
     * then start them together. Do not overlay road velocity PID on this move.
     * Heading is checked at both ends; the next image measures residual XY. */
    car_move_xy_position(x,y,70,(uint16_t)speed);
    nav_camera_x += x;
    nav_camera_y += y;
    return station_heading_ready();
}
static void nav_leave_station(void)
{
    /* Local camera corrections end at this station. The next graph leg uses
     * its configured distance unchanged, without reversing the correction. */
    nav_camera_x = nav_camera_y = 0;
    nav_road_reversed=NAV_TEMP_REVERSE_DEPARTURE_ENABLED && current_station==ST_TEMP;
#if !NAV_POINT_CALIBRATION_MODE
    PID_car_move_distance(nav_dock_mm[current_station], 0, nav_heading_target, NAV_DOCK_SPEED);
    nav_require_motion();
#endif
    /* Keep the nominal half-turn frame; only correct small visual yaw trim. */
    nav_turn(nav_road_reversed ? nav_station_yaw[ST_TEMP]:0);
    nav_undo_node_trim();
}
