/* Nine-node map and shortest-route planning.
 * Included once by main.c; shared state stays in that translation unit. */
typedef struct { int16_t x,y; } NavPoint;
static const NavPoint nav_points[9] = NAV_POINT_INITIALIZER;
/* Bits 0..8: junctions. Bits 9..20: these road midpoints. */
static const uint8_t nav_edges[12][2] = {
    {0,1},{1,2},{3,4},{4,5},{6,7},{7,8},
    {0,3},{1,4},{2,5},{3,6},{4,7},{5,8}
};
typedef struct { uint8_t count, nodes[9]; } NavLeg;
typedef struct {
    NavLeg legs[NAV_LEG_COUNT];
    uint32_t mask, preview, total_mm;
    uint16_t sequence;
    uint8_t zone, valid, cursor;
} NavMission;
static NavMission nav_mission;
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
static uint8_t nav_prepare_mission(uint8_t zone,uint32_t mask,uint16_t sequence)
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
