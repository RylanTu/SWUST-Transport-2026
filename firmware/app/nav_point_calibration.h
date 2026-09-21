#ifndef NAV_POINT_CALIBRATION_H
#define NAV_POINT_CALIBRATION_H
static uint8_t nav_test_nodes[73],nav_test_count=0,nav_test_cursor=0,nav_test_manual=0;

static uint8_t nav_test_plan(uint8_t target)
{
    NavLeg leg;uint8_t i;
    if(!nav_mission.valid || !nav_extract(nav_current_node,target,&leg)) return 0;
    for(i=0;i<leg.count;i++) nav_test_nodes[i]=leg.nodes[i];
    nav_test_count=leg.count;nav_test_cursor=0;
    return 1;
}

static void nav_test_move_next(uint8_t apply_trim)
{
    uint8_t from=nav_current_node,to=nav_test_nodes[nav_test_cursor+1];
    if(!nav_edge_open(nav_mission.mask,from,to)) safe_stop(&match_stats,"NAV EDGE CLOSED");
    hmi_show_vision_state("NAV TRAVELLING");
    nav_undo_node_trim();
    nav_world_translate(nav_points[to].x-nav_points[from].x,nav_points[to].y-nav_points[from].y,NAV_ROUTE_SPEED);
    car_move(0,0,0);
    nav_current_node=to;++nav_test_cursor;
    if(apply_trim) nav_apply_node_trim(to);
}
/* Only the dedicated map-test build enters this loop. World-axis jogs have
 * bounded steps, execute in the main thread and are undone before departure. */
static void nav_point_reply(const uint8_t *p,const char *status)
{
    char text[16]={0}; uint8_t i;
    snprintf(text,sizeof(text),"%c%c%s",p[0],p[1],status);
    for(i=0;i<15;i++) Serial_TxPacket[i]=text[i]? (uint8_t)text[i]:0;
    Serial_SetTxType('G');Serial_SendPacket();
}

static void nav_point_calibration_pause(uint8_t node)
{
    static uint8_t vision_paused=0;
    uint8_t i,p[15],last[15],have_last=0;
    int waited,value;
    char op,status[14];
    car_move(0,0,0);
    if(!vision_paused)
    {
        Serial_ClearRxPacket();Serial_SendByte('g');
        for(waited=0;waited<3000;waited+=10)
        {
            if(Serial_GetRxMessage(SERIAL_MSG_STATUS))
            {
                const char expected[]="RAW PAUSED";
                for(i=0;i<15;i++)
                    if(Serial_RxPacket[i]!=(uint8_t)(i<10?expected[i]:0)) break;
                if(i==15) {vision_paused=1;break;}
            }
            delay_ms1(10);
        }
        if(!vision_paused) safe_stop(&match_stats,"NAV PAUSE ERR");
    }
    snprintf(tjcstr,sizeof(tjcstr),"NAV CAL N%u",(unsigned)node+1);
    hmi_show_vision_state(tjcstr);
    Serial_ClearRxPacket();
    while(1)
    {
        if(!Serial_GetRxMessage('G')) {delay_ms1(10);continue;}
        for(i=0;i<15;i++) p[i]=Serial_RxPacket[i];
        if(p[0]<'0'||p[0]>'9'||p[1]<'0'||p[1]>'9'||(p[3]!='+'&&p[3]!='-'))
        {nav_point_reply(p,"FORMAT");continue;}
        for(i=4;i<7;i++) if(p[i]<'0'||p[i]>'9') break;
        if(i!=7) {nav_point_reply(p,"FORMAT");continue;}
        for(i=7;i<15;i++) if(p[i]) break;
        if(i!=15) {nav_point_reply(p,"FORMAT");continue;}
        if(have_last&&p[0]==last[0]&&p[1]==last[1])
        {nav_point_reply(p,memcmp(p,last,15)==0?status:"SEQ ERR");continue;}
        op=(char)p[2];value=(p[4]-'0')*100+(p[5]-'0')*10+p[6]-'0';
        if(p[3]=='-') value=-value;
        strcpy(status,"RANGE");
        if(op=='Q'&&value==0) strcpy(status,"NAV POINT V2");
        else if(op=='A'&&value==0)
            snprintf(status,sizeof(status),"N%02u%+04d%+04d",(unsigned)node+1,(int)nav_trim_x,(int)nav_trim_y);
        else if((op=='X'||op=='Y')&&value!=0&&value>=-10&&value<=10)
        {
            float target=(op=='X'?nav_trim_x:nav_trim_y)+(float)value;
            if(target>=-100&&target<=100)
            {
                nav_world_translate(op=='X'?(float)value:0,op=='Y'?(float)value:0,NAV_TRIM_SPEED);
                car_move(0,0,0);
                if(op=='X') nav_trim_x=target;else nav_trim_y=target;
                strcpy(status,"DONE");
            }
        }
        else if(op=='E'&&value==0)
        {
            if(!nav_test_manual) strcpy(status,"DONE");
            else strcpy(status,nav_test_cursor+1<nav_test_count?"ACCEPTED":"NO ROUTE");
        }
        else if(nav_test_manual&&(op=='J'||op=='K')&&value>=1&&value<=9)
        {
            if(!nav_test_plan((uint8_t)value-1)) strcpy(status,"UNREACHABLE");
            else strcpy(status,nav_test_count==1?"AT TARGET":"ACCEPTED");
        }
        nav_point_reply(p,status);memcpy(last,p,15);have_last=1;
        if(!nav_test_manual&&op=='E'&&value==0) {delay_ms1(500);return;}
        if(nav_test_manual&&!strcmp(status,"ACCEPTED"))
        {
            /* Reply confirms acceptance, not arrival. No automatic retries.
             * Keep the previous sequence cached across movement to suppress
             * duplicate J/K/E packets after the next stop. */
            delay_ms1(500);
            do {nav_test_move_next(op!='K'||nav_test_cursor+2>=nav_test_count);}
            while(op=='K'&&nav_test_cursor+1<nav_test_count);
            node=nav_current_node;
            snprintf(tjcstr,sizeof(tjcstr),"NAV CAL N%u",(unsigned)node+1);
            hmi_show_vision_state(tjcstr);
        }
    }
}

static void nav_point_calibration_run(const RouteConfig *config)
{
    uint8_t i,j;
    if(!config->locked||!nav_mission.valid) safe_stop(&match_stats,"PLAN INVALID");
    nav_current_node=config->start_zone==1?2:8;
    nav_test_manual=1;nav_test_count=1;nav_test_cursor=0;nav_test_nodes[0]=nav_current_node;
    for(i=0;i<NAV_LEG_COUNT;i++)
        for(j=1;j<nav_mission.legs[i].count;j++)
        {
            if(nav_test_count>=73) safe_stop(&match_stats,"NAV ROUTE SIZE");
            nav_test_nodes[nav_test_count++]=nav_mission.legs[i].nodes[j];
        }
    /* Preserve initial entry order and IMU zeroing from map-only mode. */
    mypid.integral=0;WHT101_ANGLEZCali();delay_ms1(1000);nav_turn(0);
    nav_world_translate(0,nav_points[nav_current_node].y-nav_start_points[config->start_zone-1].y,40);
    nav_world_translate(nav_points[nav_current_node].x-nav_start_points[config->start_zone-1].x,0,40);
    nav_apply_node_trim(nav_current_node);
    nav_point_calibration_pause(nav_current_node);
    safe_stop(&match_stats,"NAV CAL END");
}
#endif
