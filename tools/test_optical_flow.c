#include <assert.h>
#include <stdio.h>
#include "../firmware/drivers/hmi_uart/optical_flow.h"
static FlowConfig config={20,1,0,0,1,0,0,1,80};
static void packet(FlowDecoder *d,int x,int y,int dt,int status,uint32_t now,float yaw,int corrupt)
{
    uint8_t b[14]={0xfe,0x0a,0,0,0,0,0,0,0xe7,3,0,1,0,0x55}; unsigned i;
    b[2]=x&255; b[3]=(x>>8)&255; b[4]=y&255; b[5]=(y>>8)&255;
    b[6]=dt&255; b[7]=(dt>>8)&255; b[10]=status;
    for(i=2;i<12;i++) b[12]^=b[i];
    if(corrupt) b[12]^=1;
    for(i=0;i<14;i++) flow_decode_byte(d,&config,b[i],now,yaw,1);
}
int main(void)
{
    FlowDecoder d={0}; FlowCorrection c={0}; float dx,dy,command=0,actual=0,error;
    int i;
    packet(&d,1000,-500,10000,0xf5,10,0,0);
    assert(!d.sample.sequence); /* 第一帧没有前一姿态，不用于积分。 */
    packet(&d,1000,-500,10000,0xf5,20,0,0);
    assert(d.sample.sequence==1 && fabsf(d.sample.world_x_mm-2)<.001f);
    assert(fabsf(d.sample.world_y_mm+1)<.001f && d.sample.raw_y==-500);
    assert(d.sample.reserved==999); /* 不把预留距离当作真实高度。 */
    assert(flow_sample_fresh(&d.sample,30,100));
    assert(!flow_sample_fresh(&d.sample,121,100));
    packet(&d,30000,0,10000,0xf5,30,0,1);
    assert(d.sample.crc_errors==1 && d.sample.sequence==1);
    packet(&d,1000,0,10000,0xf5,40,0,0);
    assert(d.sample.sequence==2 && fabsf(d.sample.world_x_mm-4)<.001f);
    packet(&d,1000,0,0,0xf5,50,0,0);
    assert(!d.sample.valid && d.sample.sequence==2);
    packet(&d,1000,0,10000,79,60,0,0);
    assert(!d.sample.valid && d.sample.sequence==2);
    /* F7的valid为置信度，不是固定F5；边界及0始终无效均需覆盖。 */
    { const uint8_t quality[]={0,1,79,80,90,145,245,255}; unsigned q;
      for(q=0;q<sizeof quality;++q) {
        FlowDecoder probe={0};
        packet(&probe,69,21,5065,quality[q],10,0,0);
        packet(&probe,69,21,5065,quality[q],20,0,0);
        assert(probe.sample.valid==(quality[q]>=80));
        assert(probe.sample.sequence==(quality[q]>=80));
      }
    }
    /* 原厂完整示例帧：X=69，Y=21，dt=0x13C9=5065us，quality=90，XOR=A0。 */
    { FlowDecoder probe={0}; unsigned j,pass;
      const uint8_t b[]={0xfe,0x0a,0x45,0,0x15,0,0xc9,0x13,0x70,0,0x5a,0,0xa0,0x55};
      for(pass=0;pass<2;++pass)for(j=0;j<sizeof b;++j)
        flow_decode_byte(&probe,&config,b[j],10+10*pass,0,1);
      assert(probe.sample.valid && probe.sample.dt_us==5065 && probe.sample.status==90);
      assert(probe.sample.raw_x==69 && probe.sample.raw_y==21);
      assert(fabsf(probe.sample.world_x_mm-.138f)<.00001f);
      assert(fabsf(probe.sample.world_y_mm-.042f)<.00001f);
    }
    memset(&d,0,sizeof(d));
    packet(&d,1000,0,10000,0xf5,10,90,0);
    packet(&d,1000,0,10000,0xf5,20,90,0);
    assert(fabsf(d.sample.world_x_mm)<.001f && fabsf(d.sample.world_y_mm-2)<.001f);
    memset(&d,0,sizeof(d)); config.offset_x_mm=10;
    packet(&d,0,0,10000,0xf5,10,0,0);
    packet(&d,0,7854,10000,0xf5,20,90,0);
    assert(fabsf(d.sample.world_x_mm)<.001f && fabsf(d.sample.world_y_mm)<.001f);
    config.offset_x_mm=0;
    assert(flow_wrap(-358)==2 && flow_wrap(358)==-2);
    /* 模拟15%位移损失：位置外环应补足，且满足速度/加速度限制。 */
    for(i=0;i<200;i++) {
        float target=i<50 ? (i+1)*2.0f:100.0f;
        error=target-actual;
        { float old=c.vx;
          flow_correction_step(&c,error,0,.02f,2,60,200,2,&dx,&dy);
          assert(fabsf(c.vx)<=60.001f && fabsf(c.vx-old)<=4.001f); }
        command+=dx; actual=.85f*(target+command);
    }
    assert(fabsf(100-actual)<3);
    puts("Optical flow: signed decoding, CRC/resync, invalid/stale, axes, lever arm, bounded correction PASS");
    return 0;
}
