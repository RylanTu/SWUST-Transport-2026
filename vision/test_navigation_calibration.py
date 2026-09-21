"""Navigation export and real firmware command loop tests, no hardware."""
import sys
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock
import cv2
import numpy as np
import recognition
import calibration_workflow
from navigation_calibration import Navigation,validate
with mock.patch.dict(sys.modules,{'serial':SimpleNamespace()}):
    import calibration_web as web
ROOT=Path(__file__).resolve().parents[1]


class NavigationTests(unittest.TestCase):
    def test_geometry_validation_export_and_persistence(self):
        with tempfile.TemporaryDirectory() as folder:
            nav=Navigation(Path(folder)/'nav.json');data=nav.snapshot()['config']
            data['trims'][1]=[12,-8];data['grid_x'][1]=1190
            nav.save(data)
            self.assertEqual(Navigation(nav.path).snapshot()['nodes'][1]['trim_y'],-8)
            header=nav.header();self.assertIn('{12,-8}',header)
            self.assertIn('#define NAV_GRID_X1 1190',header)
            data['trims'][0][0]=101
            with self.assertRaises(ValueError): validate(data)
            data['trims'][0][0]=0;data['grid_y'][1]=data['grid_y'][0]
            with self.assertRaises(ValueError): validate(data)
            src=Path(folder)/'export.c';exe=Path(folder)/'export.exe'
            src.write_text(header+'\n#include <assert.h>\nstruct P{int x,y;};\nstatic const struct P nodes[9]=NAV_POINT_INITIALIZER;\nstatic const struct P trims[9]=NAV_TRIM_INITIALIZER;\nint main(void){assert(nodes[1].x==1190&&trims[1].y==-8);return 0;}')
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(src),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

    def test_web_query_jog_capture_continue_and_timeout(self):
        with tempfile.TemporaryDirectory() as folder:
            panel=web.Panel(Path(folder)/'settings.json');calls=[];trim=[0,0]
            def reply(port,seq,op,value):
                calls.append((seq,op,value))
                if op=='A': return 'N02%+04d%+04d'%tuple(trim)
                if op=='X': trim[0]+=value
                if op=='Y': trim[1]+=value
                return 'DONE'
            with mock.patch.object(web,'request',side_effect=reply):
                panel.navigation_job(None,'nav_query',None)
                panel.navigation_job(None,'nav_x',5)
                self.assertEqual(panel.state['nav_trim'],[5,0])
                panel.navigation_job(None,'nav_capture',None)
                self.assertEqual(panel.navigation.snapshot()['config']['trims'][1],[5,0])
                panel.navigation_job(None,'nav_continue',None)
                self.assertIsNone(panel.state['nav_node'])
                self.assertEqual(calls[-1],(2,'E',0))
            def timeout(port,seq,op,value):
                if op=='A': return 'N02+005+000'
                raise TimeoutError('unknown')
            with mock.patch.object(web,'request',side_effect=timeout):
                panel.navigation_job(None,'nav_query',None)
                with self.assertRaises(TimeoutError): panel.navigation_job(None,'nav_x',1)
            self.assertTrue(panel.state['uncertain'])
            with self.assertRaises(ValueError): panel.start_job('nav_x',11)
            with self.assertRaises(ValueError): panel.start_job('nav_continue')
            panel.state.update(nav_node=2,nav_trim=[0,0],uncertain=False)
            with mock.patch.object(web,'request',return_value='N03+000+000') as req:
                with self.assertRaises(ValueError): panel.navigation_job(None,'nav_continue',None)
                self.assertEqual(req.call_count,1)
                self.assertEqual(req.call_args.args[2],'A')
                self.assertIsNone(panel.state['nav_node'])

    def test_actual_firmware_limits_duplicate_and_continue(self):
        header=(ROOT/'firmware/app/nav_point_calibration.h').as_posix()
        source=r'''
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <setjmp.h>
#define SERIAL_MSG_STATUS 'S'
#define NAV_LEG_COUNT 8
#define NAV_ROUTE_SPEED 80
typedef struct {uint8_t count,nodes[9];} NavLeg;
typedef struct {int locked,start_zone;} RouteConfig;
static struct {int valid;uint32_t mask;NavLeg legs[8];} nav_mission={1,0,{{0,{0}}}};
static struct {int x,y;} nav_points[9]={{0,0},{100,0},{200,0}},nav_start_points[2]={{0,0},{0,0}};
static uint8_t nav_current_node;
static struct {int integral;} mypid;
static jmp_buf finished;
static int nav_extract(uint8_t from,uint8_t to,NavLeg *leg){if(to==8)return 0;leg->count=0;leg->nodes[leg->count++]=from;while(from!=to){from+=(from<to?1:-1);leg->nodes[leg->count++]=from;}return 1;}
static int nav_edge_open(uint32_t mask,int from,int to){(void)mask;return from+1==to||to+1==from;}
static void nav_turn(int yaw){assert(yaw==0);}
static void WHT101_ANGLEZCali(void){}
uint8_t Serial_RxPacket[15],Serial_TxPacket[15];
static float nav_trim_x,nav_trim_y,x_total,y_total;
static int sent_pause,index_request,index_reply,moves,match_stats,trim_applies;
static char tjcstr[80];
static const char *commands[]={"00Q+000","01A+000","02X+010","02X+010","02X+005","03Y-010","04X+011","05E+000","00Q+000","01A+000","02E+000","00Q+000","01J+009","02J+003","02J+003","03A+000","04K+003","05A+000","06J+003","07E+000","08X+011","09K+009","10A+000","11K+001","12A+000","13J+003","14A+000","15E+000","15E+000","16A+000","17E+000"};
static const char *answers[]={"NAV POINT V2","N03+000+000","DONE","DONE","SEQ ERR","DONE","RANGE","DONE","NAV POINT V2","N04+002-003","DONE","NAV POINT V2","UNREACHABLE","ACCEPTED","ACCEPTED","N02+000+000","ACCEPTED","N03+000+000","AT TARGET","NO ROUTE","RANGE","UNREACHABLE","N03+000+000","ACCEPTED","N01+000+000","ACCEPTED","N02+000+000","ACCEPTED","ACCEPTED","N03+000+000","NO ROUTE"};
static void car_move(int a,int b,int c){(void)a;(void)b;(void)c;}
static void Serial_ClearRxPacket(void){}
static void Serial_SendByte(char c){assert(c=='g');sent_pause++;}
static int Serial_GetRxMessage(char kind){memset(Serial_RxPacket,0,15);if(kind=='S'){memcpy(Serial_RxPacket,"RAW PAUSED",10);return 1;}if(index_request==(int)(sizeof(commands)/sizeof(commands[0])))longjmp(finished,1);memcpy(Serial_RxPacket,commands[index_request++],7);return 1;}
static void delay_ms1(int v){(void)v;}
static void safe_stop(void *a,const char *b){(void)a;(void)b;assert(0);}
static void hmi_show_vision_state(const char *s){(void)s;}
static void Serial_SetTxType(char c){assert(c=='G');}
static void Serial_SendPacket(void){size_t size=strlen(answers[index_reply]);assert(!memcmp(Serial_TxPacket+2,answers[index_reply],size));for(size_t i=size+2;i<15;i++)assert(Serial_TxPacket[i]==0);index_reply++;}
#define NAV_TRIM_SPEED 25
static void nav_world_translate(float x,float y,int speed){assert(speed==25||speed==80||speed==40);moves++;x_total+=x;y_total+=y;}
static void nav_undo_node_trim(void){nav_trim_x=nav_trim_y=0;}
static void nav_apply_node_trim(uint8_t node){(void)node;nav_trim_x=nav_trim_y=0;trim_applies++;}
'''+ '#include "'+header+'"\n'+r'''
int main(void){(void)nav_point_calibration_run;nav_point_calibration_pause(2);assert(moves==2&&x_total==10&&y_total==-10);assert(nav_trim_x==10&&nav_trim_y==-10);nav_trim_x=2;nav_trim_y=-3;nav_point_calibration_pause(3);assert(sent_pause==1&&index_reply==11);nav_test_manual=1;nav_test_count=1;nav_test_cursor=0;nav_test_nodes[0]=0;nav_current_node=0;x_total=y_total=0;nav_trim_x=nav_trim_y=0;if(!setjmp(finished))nav_point_calibration_pause(0);assert(nav_current_node==2&&moves==8&&x_total==200&&y_total==0&&index_reply==31&&trim_applies==5);return 0;}
'''
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'nav.c';exe=Path(folder)/'nav.exe';path.write_text(source)
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(path),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

    def test_destination_acceptance_same_node_and_unreachable(self):
        with tempfile.TemporaryDirectory() as folder:
            panel=web.Panel(Path(folder)/'settings.json')
            panel.state.update(version='NAV POINT V2',nav_node=2,nav_trim=[0,0])
            def reply(port,seq,op,value):
                return 'N02+000+000' if op=='A' else 'ACCEPTED'
            with mock.patch.object(web,'request',side_effect=reply) as req:
                panel.navigation_job(None,'nav_goto_target',5)
                self.assertEqual(req.call_args.args[2:],('K',5))
                self.assertIsNone(panel.state['nav_node'])
                self.assertEqual(panel.state['nav_target'],5)
                self.assertEqual(req.call_count,2)  # acceptance does not trigger arrival polling
            panel.state.update(nav_node=2,nav_trim=[0,0])
            with mock.patch.object(web,'request',side_effect=lambda p,s,o,v:'N02+000+000' if o=='A' else 'AT TARGET'):
                panel.navigation_job(None,'nav_goto_step',2)
                self.assertEqual(panel.state['nav_node'],2)
            panel.state.update(nav_node=2,nav_trim=[0,0])
            with mock.patch.object(web,'request',side_effect=lambda p,s,o,v:'N02+000+000' if o=='A' else 'UNREACHABLE') as req:
                with self.assertRaises(ValueError):panel.navigation_job(None,'nav_goto_step',9)
                self.assertEqual(req.call_args.args[2:],('J',9))
                self.assertEqual(panel.state['nav_node'],2)
                self.assertEqual(req.call_count,2)
            for value in [0,10,True,1.5]:
                with self.assertRaises(ValueError): panel.start_job('nav_goto_target',value)

    def test_old_navigation_firmware_does_not_receive_destination(self):
        class Port:
            def __enter__(self): return self
            def __exit__(self,*args): pass
            def fileno(self): return 1
            def reset_input_buffer(self): pass
        with tempfile.TemporaryDirectory() as folder:
            panel=web.Panel(Path(folder)/'settings.json');panel.motion_lock.acquire()
            with mock.patch.object(web,'uart_users',return_value=[]),mock.patch.object(web.serial,'Serial',return_value=Port(),create=True),mock.patch.dict(sys.modules,{'fcntl':SimpleNamespace(ioctl=lambda *args:None),'termios':SimpleNamespace(TIOCEXCL=0)}),mock.patch.object(web,'request',return_value='NAV POINT V1') as req:
                panel.job_worker('nav_goto_target',5)
            self.assertEqual(req.call_count,1)
            self.assertEqual(req.call_args.args[2],'Q')
            self.assertIn('V2',panel.state['error'])

    def test_actual_world_mapping_apply_and_reverse_trim(self):
        code=(ROOT/'firmware/app/main.c').read_text(encoding='utf-8')
        fragment=code[code.index('static void nav_world_translate('):code.index('static void nav_turn(float yaw)\n{')]
        source=r'''
#include <stdint.h>
#include <assert.h>
#define NAV_WORLD_X_SIGN (-1.0f)
#define NAV_WORLD_Y_SIGN (1.0f)
#define NAV_TRIM_SPEED 25
static float nav_heading_target,nav_trim_x,nav_trim_y,a_total,b_total;
static int calls;
static struct {int x,y;} nav_node_trims[9]={{0,0},{8,-7}};
static void PID_car_move_distance(float a,float b,float yaw,int speed){assert(yaw==0&&speed==25);a_total+=a;b_total+=b;calls++;}
'''+fragment+r'''
int main(void){nav_apply_node_trim(1);assert(a_total==7&&b_total==8&&calls==2);nav_undo_node_trim();assert(a_total==0&&b_total==0&&calls==4);nav_undo_node_trim();assert(calls==4);return 0;}
'''
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'world.c';exe=Path(folder)/'world.exe';path.write_text(source)
            subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(path),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)


if __name__=='__main__': unittest.main()
