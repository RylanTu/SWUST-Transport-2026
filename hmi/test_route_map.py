"""Host checks for the actual navigation, UART parser and pre-start state machine.
No motor, serial port, camera, programmer or connected device is accessed.
"""
from pathlib import Path
import ctypes
import importlib.util
import json
import random
import subprocess
import tempfile

BASE=Path(__file__).resolve().parents[1]

TEST=r"""
static uint32_t cases, pairs, reachable, frames, corruptions, recoveries;
static PrestartState api_state;
static uint32_t rng=0x20260831;
static uint32_t random_mask(void) { rng=rng*1664525U+1013904223U;return (rng>>5)&NAV_MASK_ALL; }
/* Independent reference: derive grid adjacency arithmetically, not nav_edges. */
static int reference(uint32_t mask,int from,int to)
{
    int dist[9],used[9]={0},i,a,step;
    if(mask&((1UL<<from)|(1UL<<to))) return -1;
    for(i=0;i<9;++i)dist[i]=1000000;
    dist[from]=0;
    for(step=0;step<9;++step){
        a=-1;for(i=0;i<9;++i)if(!used[i]&&(a<0||dist[i]<dist[a]))a=i;
        if(a<0||dist[a]==1000000)break;used[a]=1;
        for(i=0;i<9;++i){
            int dr=abs(i/3-a/3),dc=abs(i%3-a%3),edge,cost;
            if(dr+dc!=1 || (mask&(1UL<<i)))continue;
            edge=dr==0?a/3*2+(i%3<a%3?i%3:a%3):6+(i/3<a/3?i/3:a/3)*3+a%3;
            if(mask&(1UL<<(edge+9)))continue;
            cost=abs(nav_points[i].x-nav_points[a].x)+abs(nav_points[i].y-nav_points[a].y);
            if(dist[a]+cost<dist[i])dist[i]=dist[a]+cost;
        }
    }
    return dist[to]==1000000?-1:dist[to];
}
static void check_mask(uint32_t mask)
{
    unsigned from,to,zone,i,j;
    NavLeg leg;
    nav_floyd(mask);
    for(from=0;from<9;++from) for(to=0;to<9;++to)
    {
        int expected=reference(mask,from,to);
        assert(nav_extract(from,to,&leg)==(expected>=0));
        if(expected>=0)
        {
            unsigned measured=0;for(i=1;i<leg.count;++i)measured+=abs(nav_points[leg.nodes[i]].x-nav_points[leg.nodes[i-1]].x)+abs(nav_points[leg.nodes[i]].y-nav_points[leg.nodes[i-1]].y);assert(measured==(unsigned)expected);
            assert(leg.nodes[0]==from && leg.nodes[leg.count-1]==to);
            assert(nav_dist[from][to]==(unsigned)expected);
            for(i=1;i<leg.count;++i) assert(nav_edge_open(mask,leg.nodes[i-1],leg.nodes[i]));
        }
        ++pairs;
    }
    for(zone=1;zone<=2;++zone)
    {
        const uint8_t stops[8]={5,1,7,3,1,7,3,0};
        int expected=1;
        unsigned prev=zone==1?2:8;
        uint32_t length=0,preview=0;
        for(i=0;i<8;++i)
        {
            unsigned target=i==7?(zone==1?2:8):stops[i];
            int distance=reference(mask,prev,target);
            if(distance<0) expected=0;else length+=(unsigned)distance;
            prev=target;
        }
        assert(nav_prepare_mission(zone,mask,42)==expected);
        assert(nav_mission.valid==expected);
        if(expected)
        {
            NavMission snapshot=nav_mission;
            ++reachable;
            assert(nav_mission.total_mm==length && nav_mission.sequence==42);
            memset(nav_dist,0,sizeof(nav_dist));memset(nav_next,0xFF,sizeof(nav_next));
            for(i=0;i<8;++i)
            {
                const NavLeg *cached;
                nav_mission.cursor=(uint8_t)i;
                cached=nav_cached_leg(zone,mask,snapshot.legs[i].nodes[0],snapshot.legs[i].nodes[snapshot.legs[i].count-1]);
                assert(cached && memcmp(cached,&snapshot.legs[i],sizeof(NavLeg))==0);
                for(j=0;j<cached->count;++j)
                {
                    preview|=1UL<<cached->nodes[j];
                    if(j) preview|=1UL<<(9+nav_edge_index(cached->nodes[j-1],cached->nodes[j]));
                }
            }
            assert(preview==nav_mission.preview && !(preview&mask));
            nav_mission.cursor=8;assert(!nav_cached_leg(zone,mask,3,zone==1?2:8));
        }
        ++cases;
    }
}
static void reset_rx(void) { hmi_config_ready=hmi_config_locked=hmi_rx_count=0; }
static void feed(const uint8_t *p,unsigned n) { unsigned i;for(i=0;i<n;++i) HMI_ProcessRxByte(p[i]); }
static void make_frame(uint8_t *f,uint8_t kind,uint16_t seq,uint16_t nonce,uint8_t zone,uint32_t mask)
{
    unsigned i;
    f[0]=167;f[1]=4;f[2]=kind;f[3]=seq;f[4]=seq>>8;f[5]=nonce;f[6]=nonce>>8;
    f[7]=zone;f[8]=mask;f[9]=mask>>8;f[10]=mask>>16;f[11]=mask>>24;f[12]=0;f[13]=122;
    for(i=0;i<12;++i) f[12]^=f[i];
}
static void packet_case(uint32_t mask,uint8_t zone,uint8_t kind)
{
    unsigned i;uint8_t f[14],bad[14];
    make_frame(f,kind,0xA77A,kind==2?0xFFFF:0,zone,mask);
    reset_rx();feed(f,14);
    assert(hmi_config_ready && hmi_packet.obstacle_mask==mask && hmi_packet.start_zone==zone && hmi_packet.kind==kind && hmi_packet.sequence==0xA77A);
    ++frames;
    for(i=0;i<112;++i)
    {
        memcpy(bad,f,14);bad[i/8]^=(uint8_t)(1U<<(i%8));
        reset_rx();feed(bad,14);assert(!hmi_config_ready);++corruptions;
    }
    for(i=1;i<14;++i)
    {
        reset_rx();feed(f,i);feed(f,14);
        assert(hmi_config_ready && hmi_packet.obstacle_mask==mask);++recoveries;
    }
    reset_rx();hmi_config_locked=1;feed(f,14);assert(!hmi_config_ready);
}
void api_reset(void)
{
    reset_rx();memset(&api_state,0,sizeof(api_state));memset(&nav_mission,0,sizeof(nav_mission));
    api_state.current.start_zone=1;api_state.valid=1;
}
int api_feed(const uint8_t *data,unsigned length)
{
    HMI_RoutePacket packet;
    feed(data,length);
    if(!hmi_config_ready) return 255;
    packet=hmi_packet;hmi_config_ready=0;
    return prestart_receive(&api_state,&packet);
}
int api_tick(unsigned pressed) { return prestart_tick(&api_state,(uint8_t)pressed); }
void api_reply(uint32_t *out)
{
    out[0]=api_state.current.sequence;out[1]=api_state.current.start_zone;
    out[2]=api_state.current.obstacle_mask;out[3]=api_state.nonce;
    out[4]=api_state.reply;out[5]=nav_mission.valid?nav_mission.preview:0;
    out[6]=api_state.started;out[7]=nav_mission.valid;
}
void suite(void)
{
    unsigned i,j;uint8_t f[14];
    for(i=0;i<512;++i) check_mask(i);
    for(i=1;i<4096;++i) check_mask(i<<9);
    for(i=0;i<4096;++i) check_mask(random_mask());
    for(i=0;i<21;++i) for(j=i+1;j<21;++j) check_mask((1UL<<i)|(1UL<<j));
    for(i=0;i<21;++i) for(j=0;j<8;++j) packet_case(1UL<<i,j/4+1,j%4);
    for(i=0;i<512;++i) packet_case(random_mask(),i%2+1,i%3);
    assert(!nav_prepare_mission(0,0,0));assert(!nav_prepare_mission(3,0,0));
    assert(!nav_prepare_mission(1,1UL<<21,0));
    assert(!nav_extract(9,0,(NavLeg*)f));assert(!nav_extract(0,9,(NavLeg*)f));assert(!nav_extract(0,0,0));
    /* Corrupt semantics with a correctly recomputed checksum. */
    for(i=0;i<4;++i)
    {
        make_frame(f,i==0?4:1,0,0,i==1?0:1,i==2?1UL<<21:0);
        if(i==3) {f[1]=3;f[12]^=7;}
        reset_rx();feed(f,14);assert(!hmi_config_ready);
    }
    reset_rx();{const uint8_t old[]={166,2,1,0,0,165,106};feed(old,7);assert(!hmi_config_ready);}
}
uint32_t metric(unsigned i)
{
    uint32_t values[]={cases,pairs,reachable,frames,corruptions,recoveries,sizeof(nav_mission)+sizeof(nav_dist)+sizeof(nav_next)};
    return values[i];
}
"""

def main():
    code=(BASE/'firmware/app/main.c').read_text(encoding='utf-8')
    uart=(BASE/'firmware/drivers/vision_uart/uart6_ckp.c').read_text(encoding='utf-8')
    header=(BASE/'firmware/drivers/vision_uart/uart6_ckp.h').read_text(encoding='utf-8')
    packet=header[header.index('typedef struct'):header.index('} HMI_RoutePacket;')+len('} HMI_RoutePacket;')]
    import sys,re
    sys.path.insert(0,str(BASE/'firmware/tests'))
    from source_for_tests import c_function,read_main
    from build_profile import profile_flags
    code=read_main(BASE/'firmware/app/main.c')
    graph='\n'.join(line for line in code.splitlines() if line.startswith('#define NAV_'))+'\n'
    graph+=code[code.index('typedef struct { int16_t x,y; } NavPoint;'):code.index('/* 比赛公共状态声明，')]
    graph+=code[code.index('static const NavPoint nav_points'):code.index('/* ROUTE_GRAPH_TEST_END */')]
    state=re.search(r'typedef struct\s*\{[^{}]*\} PrestartState;',code).group(0)
    state+='\n'.join(c_function(code,n) for n in ('prestart_receive','prestart_tick'))
    globals_code=uart[uart.index('#define HMI_CONFIG_HEAD'):uart.index('/********')]
    parser=uart[uart.index('void HMI_ProcessRxByte(uint8_t data)'):uart.index('/* ROUTE_RX_TEST_END */')]
    nav_header='#include <math.h>\n#include <stdio.h>\n#include "robot_config.h"'
    source='#include <stdint.h>\n#include <assert.h>\n#include <stdlib.h>\n#include <string.h>\n'+nav_header+'\n'+'\n'.join((packet,globals_code,graph,state,parser,TEST))
    nav_go=c_function(code,'nav_go_path')
    assert 'nav_cached_leg(' in nav_go and 'nav_plan(' not in nav_go and 'nav_prepare_mission(' not in nav_go and 'nav_floyd(' not in nav_go
    spec=importlib.util.spec_from_file_location('panel_builder',BASE/'hmi/build_panel.py')
    builder=importlib.util.module_from_spec(spec);spec.loader.exec_module(builder)
    report=json.loads((BASE/'hmi/SmartTransport_TJC3224_MAP21.check.json').read_text(encoding='utf-8'))
    # Reload the generated HMI, rather than reconstructing its event source.
    import sys
    sys.path.insert(0,str(BASE/'tmp/tjc-usart-hmi-toolchain'))
    from usarthmi.hmi_inspect import inspect_hmi
    from usarthmi.page_format import parse_page_data
    hmi=BASE/'hmi/SmartTransport_TJC3224_MAP21.HMI'
    entry=next(e for e in inspect_hmi(hmi).entries if e.name=='0.pa')
    page=parse_page_data(hmi.read_bytes()[entry.data_offset:entry.data_offset+entry.length])
    Panel=builder.panel_simulator(page)
    with tempfile.TemporaryDirectory(prefix='transport-nav21-') as directory:
        cfile=Path(directory)/'nav21.c';dll=Path(directory)/'nav21.dll'
        cfile.write_text(source,encoding='utf-8')
        subprocess.run(['gcc']+profile_flags(directory,NAV_HEADING_PLANNER_ENABLED=0,NAV_OUTER_RIGHT_ARM_ROUTE_ENABLED=0)+['-I'+str(BASE/'firmware/app'),'-I'+str(BASE/'firmware/drivers/board'),'-Wno-unused-function','-Wno-misleading-indentation','-std=c99','-Wall','-Wextra','-Werror','-O2','-shared',str(cfile),'-lm','-o',str(dll)],check=True)
        lib=ctypes.CDLL(str(dll));lib.api_feed.argtypes=[ctypes.POINTER(ctypes.c_uint8),ctypes.c_uint];lib.api_reply.argtypes=[ctypes.POINTER(ctypes.c_uint32)]
        lib.suite()
        metrics=[lib.metric(i) for i in range(7)]
        def transmit(panel):
            raw=bytes(panel.tx);panel.tx.clear()
            return lib.api_feed((ctypes.c_uint8*len(raw)).from_buffer_copy(raw),len(raw))
        def state_values():
            out=(ctypes.c_uint32*8)();lib.api_reply(out);return list(out)
        def deliver(panel,override=None):
            v=state_values() if override is None else override
            panel.reply(v[4],nonce=v[3],sequence=v[0],zone=v[1],mask=v[2],path=v[5])
        def press():
            lib.api_tick(0);lib.api_tick(1);lib.api_tick(1);return lib.api_tick(1)
        integrated=0
        rng=random.Random(21)
        for zone in (1,2):
            for mask in [0]+[1<<i for i in range(21)]+[rng.randrange(1<<21) for _ in range(96)]:
                lib.api_reset();p=Panel();p.event(f'b{zone}');transmit(p)
                for i in range(21):
                    if mask&(1<<i):p.event(f'b{i+3}');transmit(p)
                p.event('b0');result=transmit(p);deliver(p)
                assert result in (1,2)
                if result==1:
                    old=state_values()
                    p.event('b23');assert transmit(p)==0;deliver(p,old)
                    assert p.values['cfgok']==0 and state_values()[7]==0
                    assert press()!=3
                # Return to a known feasible configuration for race and freeze tests.
                p.event('b24');transmit(p);p.event('b0');assert transmit(p)==1;deliver(p)
                assert press()==3
                freeze=state_values()
                p.event('b12');assert transmit(p)==0 # edit before the freeze request arrives
                deliver(p,freeze);assert p.values['runlock']==0 and not p.tx
                p.event('b24');transmit(p);p.event('b0');transmit(p);deliver(p)
                assert press()==3;deliver(p)
                lost=bytes(p.tx);p.tx.clear()
                for _ in range(150):lib.api_tick(0)
                assert state_values()[4]==5;deliver(p)
                assert p.values['runlock']==0 and not state_values()[7]
                assert lib.api_feed((ctypes.c_uint8*14).from_buffer_copy(lost),14)==255
                p.event('b0');assert transmit(p)==1;deliver(p)
                assert press()==3;deliver(p)
                assert transmit(p)==4;deliver(p)
                assert state_values()[6]==1 and p.values['runlock']==1
                integrated+=1
        # Drop the Windows DLL handle before TemporaryDirectory cleanup.
        import _ctypes
        _ctypes.FreeLibrary(lib._handle)
    keys=['mission_configurations','path_pairs','mission_reachable','valid_frames','single_bit_corruptions_rejected','truncation_recoveries','planner_static_bytes']
    result=dict(zip(keys,metrics))
    result.update(panel_mcu_integrated_cases=integrated,event_tests=report['event_tests'],
        execution_uses_cache_only=True,algorithm='Floyd; shortest distance on conservative fixed-road topology',
        hardware_tested=False,official_hmi_compile_verified=False,
        note='Samples of mixed masks, not all 2^21 combinations; no physical clearance or motion accuracy certification.')
    (BASE/'hmi/SmartTransport_TJC3224_MAP21.tests.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
