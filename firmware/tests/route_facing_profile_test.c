#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot_config.h"
#include "route_facing_profile.h"
#include "heading_pd.h"

static void near(float actual,float expected)
{
    assert(fabsf(actual-expected)<0.05f);
}

int main(void)
{
    RoutePathProfile forward,reverse,start;
    RouteFeedProfile start_feed;
    RoutePathPoint a[3]={{0,0},{500,0},{500,500}};
    RoutePathPoint b[3]={{0,0},{-500,0},{-500,-500}};
    RoutePathPoint c[4]={{0,0},{1050,-125},{1895,-125},{1895,-1050}};
    float arc_middle=400.0f+0.25f*3.14159265359f*100.0f;
    assert(route_path_build(&forward,a,3,100));
    assert(route_path_build(&reverse,b,3,100));
    near(route_facing_heading(&forward,0),0);
    near(route_facing_heading(&forward,arc_middle),-45);
    near(route_facing_heading(&forward,forward.length),-90);
    near(route_facing_heading(&reverse,0),-180);
    near(route_facing_heading(&reverse,reverse.length),90);
    assert(route_facing_step_mm(&forward,0,100,0,1)>99.9f);
    assert(route_facing_step_mm(&reverse,0,100,0,-1)<-99.9f);
    assert(!route_path_build(&start,c,4,150));
    assert(route_path_build_start(&start,c,4,150));
    near(route_facing_heading(&start,0),6.79f);
    near(route_facing_heading(&start,start.length),90);
    assert(route_feed_build_scan_corner_soft(&start_feed,&start,NAV_ROUTE_SPEED,
        NAV_CURVE_SPEED,NAV_ROUTE_RAMP_MS,0,NAV_CENTER_CURVE_SPEED,
        1,NAV_QR_SPEED,NAV_ROUTE_BRAKE_MS,NAV_CENTER_CURVE_BRAKE_MS,
        NAV_CENTER_CURVE_RAMP_MS));
    assert(start_feed.count>=4 && start_feed.parts[1].start>0);
    /* Blending preserves endpoint headings, corner midpoint and wrap continuity. */
    near(route_facing_heading_blended(&forward,0,30),0);
    near(route_facing_heading_blended(&forward,arc_middle,30),-45);
    near(route_facing_heading_blended(&forward,forward.length,30),-90);
    assert(route_facing_yaw_feedforward(&forward,100,110,30,25,.67f)==0);
    assert(route_facing_yaw_feedforward(&forward,420,430,30,25,.67f)<0);
    assert(route_facing_yaw_feedforward(&reverse,420,430,30,25,.67f)<0);
    { float sum=0,previous=0;
      for(float t=0;t<forward.length;t+=1) {
        float end=fminf(t+1,forward.length);
        float ff=route_facing_yaw_feedforward(&forward,t,end,30,25,.67f);
        sum+=ff*.025f/.67f;
        assert(fabsf(ff-previous)<1.1f); /* no entry/exit rate step */
        previous=ff;
      }
      near(sum,-90);
    }
    { HeadingPD pd; heading_pd_reset(&pd,0);
      /* Target and measured yaw advance equally: no setpoint derivative kick. */
      near(heading_pd_output_target_timed(&pd,0,1,3,7.5f,230,50),-1.875f);
      heading_pd_reset(&pd,0);
      near(heading_pd_output_target_timed(&pd,1,1,3,7.5f,230,50),3);
    }
    /* Shallow departure join: straight heading stays constant after the join,
     * and its derivative must not be spread across the whole straight part. */
    near(route_facing_heading_blended(&start,1100,30),0);
    { float peak=0;
      for(float t=0;t<start_feed.total_ms;t+=25) {
        float ff=route_facing_yaw_feedforward(&start,
            route_feed_distance(&start_feed,t),route_feed_distance(&start_feed,t+25),
            30,25,NAV_CURVE_YAW_FF_RPM_PER_DEG_S);
        peak=fmaxf(peak,fabsf(ff));
      }
      assert(peak<200);
    }
    /* Early yaw never changes intended world displacement, at any heading. */
    for(int direction=-1;direction<=1;direction+=2) {
      for(int yaw=-180;yaw<=180;yaw+=15) {
        float f,l,h=yaw*.01745329252f,dx=7,dy=-3;
        route_displacement_to_body(dx,dy,yaw,direction,&f,&l);
        near(direction*(f*cosf(h)+l*sinf(h)),dx);
        near(direction*(-f*sinf(h)+l*cosf(h)),dy);
      }
    }
    /* A 220mm lead begins yaw before arc entry; end tangent remains unchanged. */
    assert(route_facing_heading_blended(&forward,300+220,30)<-60);
    near(route_facing_heading_blended(&forward,forward.length+220,30),-90);
    puts("facing path: tangent yaw follows rounded corner; forward/reverse use no lateral command");
    return 0;
}
