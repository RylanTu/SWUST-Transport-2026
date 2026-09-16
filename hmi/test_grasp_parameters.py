"""Exercise the actual HMI events and compiled firmware state machine."""
from pathlib import Path
import functools,json,re,subprocess,sys,tempfile,unittest
from build_panel import panel_simulator
BASE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(BASE/'tmp/tjc-usart-hmi-toolchain'))
from usarthmi.hmi_inspect import inspect_hmi
from usarthmi.page_format import parse_page_data

class GraspTests(unittest.TestCase):
    def setUp(self):
        path=BASE/'hmi/SmartTransport_TJC3224_MAP21_GRASP_UNIVERSAL.HMI'
        raw=path.read_bytes();entry=next(e for e in inspect_hmi(path).entries if e.name=='0.pa')
        self.page=parse_page_data(raw[entry.data_offset:entry.data_offset+entry.length])
        self.p=panel_simulator(self.page)()
    def frame(self,action):
        p=self.p;data=bytes(p.tx);p.tx.clear()
        expected=bytes([167,4,5])+p.values['mseq'].to_bytes(2,'little')+action.to_bytes(2,'little')
        expected+=bytes([p.values['mpos']])+p.values['mstep'].to_bytes(4,'little')
        expected+=bytes([functools.reduce(int.__xor__,expected),122])
        self.assertEqual(data,expected);return p.values['mseq']
    def reply(self,state,busy=0,seq=None,mode=1):
        p=self.p;p.values.update(mstate=state,mbusy=busy,mmode=mode,mack=p.values['mseq'] if seq is None else seq)
        p.event('b54','codesdown-',True)
    def test_zero_double_tap_busy_stop_duplicate_and_exit(self):
        p=self.p;p.event('b52');seq=self.frame(1)
        self.assertEqual(p.values['calview'],2);self.assertFalse(p.visible['b0']);self.assertFalse(p.visible['b30'])
        self.reply(1,seq=seq-1);self.assertEqual(p.values['mpending'],1)
        p.event('b42');self.assertEqual(self.frame(1),seq);self.reply(1)
        p.event('b38');self.assertFalse(p.tx);p.event('b38');self.frame(9);self.reply(6)
        p.event('b40');seq=self.frame(11);self.assertEqual(p.values['b42.txt'],'停止')
        p.event('b37');self.assertFalse(p.tx)
        self.reply(3,busy=1);self.assertFalse(p.enabled['b41']);self.assertTrue(p.enabled['b42'])
        p.event('b42');self.assertNotEqual(self.frame(15),seq);self.reply(8)
        self.assertEqual(p.values['mbusy'],0);self.assertTrue(p.enabled['b38'])
        p.event('b42');self.frame(8);self.reply(5);self.assertEqual(p.values['calview'],0)
        self.assertTrue(p.visible['b52']);self.assertEqual(p.values['cfgok'],0);self.assertEqual(p.tx[2],0)
    def test_selection_steps_save_stays_and_color_labels_restored(self):
        p=self.p;p.event('b52');self.frame(1);self.reply(1)
        p.event('b34');self.assertEqual(p.values['mstep'],10)
        p.event('b35');self.assertEqual(p.values['mpos'],2)
        p.event('b37');self.frame(5);self.reply(2)
        p.event('b41');self.frame(7);self.reply(4);self.assertEqual(p.values['calview'],2)
        p.event('b46');self.assertFalse(p.tx);p.event('b46');self.frame(14);self.reply(7)
        p.event('b42');self.frame(8);self.reply(5);p.tx.clear()
        p.event('b30');self.assertEqual(p.values['calview'],1)
        self.assertEqual(p.values['b39.txt'],'采样');self.assertEqual(p.values['b38.txt'],'浅蓝6')
        self.assertEqual(p.values['t13.txt'],'颜色标定');self.assertFalse(p.visible['b52']);self.assertEqual(p.tx[2],4)
    def test_formal_mode_is_read_only_and_uses_same_screen(self):
        p=self.p;p.event('b52');self.frame(1);self.reply(15,mode=0)
        self.assertTrue(p.enabled['b31']);self.assertTrue(p.enabled['b32']);self.assertTrue(p.enabled['b42'])
        for i in set(range(33,47))-{42}:self.assertFalse(p.enabled['b'+str(i)])
        p.event('b32');self.frame(3);self.reply(15,mode=0)
        p.event('b42');self.frame(8);self.reply(5,mode=0);self.assertEqual(p.values['calview'],0)

    def test_named_code_defaults_match_runtime_order(self):
        header=(BASE/'firmware/app/grasp_defaults.h').read_text(encoding='ascii')
        source=(BASE/'firmware/app/grasp_params.c').read_text(encoding='utf-8')
        keys=re.search(r'gp_keys\[GP_COUNT\]=\{([^;]+)\}',source).group(1).replace('"','').split(',')
        self.assertEqual(len(keys),26)
        for key in keys:self.assertRegex(header,rf'#define {key} -?\d+')
        self.assertIn('GP_DEFAULT_VALUES',source)
        main=(BASE/'firmware/app/main.c').read_text(encoding='utf-8')
        self.assertIn('gp_format_value(grasp.param,&grasp.draft',main)
        self.assertIn('gp_keys[p]',source)
        self.assertIn('hmi_number("mmode",GRASP_TUNING_ENABLED)',main)

    def test_memory_and_runtime_texts(self):
        blocks={b.objname:b for b in self.page.blocks}
        caps={n:int.from_bytes(b.get_field('txt_maxl').value,'little') for n,b in blocks.items() if b.get_field('txt_maxl')}
        for b in blocks.values():
            for token in b.event_tokens:
                if '.txt="' in token and not token.startswith('if('):
                    target,literal=token.split('=',1);self.assertLessEqual(len(json.loads(literal).encode()),caps[target.split('.')[0]])
        self.assertGreaterEqual(caps['t14'],40);self.assertGreaterEqual(caps['t16'],40)
        report=json.loads((BASE/'hmi/SmartTransport_TJC3224_MAP21_GRASP_UNIVERSAL.check.json').read_text(encoding='utf-8'))
        self.assertLess(report['estimated_total_ram_bytes'],3584-256)
    def test_running_cannot_enter_and_route_acks_ignored(self):
        p=self.p;p.values['cfgok']=1;p.reply(3,nonce=1);p.tx.clear();p.event('b52');self.assertFalse(p.tx)
        p=panel_simulator(self.page)();self.p=p;p.event('b52');self.frame(1);self.reply(1)
        p.reply(3,nonce=3);self.assertEqual(p.values['runlock'],0);self.assertFalse(p.tx)
    def test_compiled_runtime(self):
        source=(BASE/'firmware/app/grasp_params.c').read_text(encoding='utf-8')
        source=re.sub(r'^#include "(?:stm32f4xx|PWM|Emm_V5|delay)\.h"\s*$', '',source,flags=re.M)
        source=source.replace('#define GP_BANK0 0x080C0000U','#define GP_BANK0 ((uintptr_t)bank0)')
        source=source.replace('#define GP_BANK1 0x080E0000U','#define GP_BANK1 ((uintptr_t)bank1)')
        harness=(BASE/'hmi/test_grasp_runtime.c').read_text(encoding='utf-8').replace('__RUNTIME__',source)
        main=(BASE/'firmware/app/main.c').read_text(encoding='utf-8')
        start=main.index('/* Saved settings are shared by tuning');end=main.index('//if task_choose',start)
        raw=(BASE/'hmi/test_raw_defaults.c').read_text(encoding='utf-8').replace('__RAW_FUNCTIONS__',main[start:end])
        harness=harness.replace('static unsigned seq=0;',raw+'\nstatic unsigned seq=0;')
        harness=harness.replace('request(1,1,1);request(11,1,1);','check_raw_defaults();request(1,1,1);request(11,1,1);')
        collect=main[main.index('static uint8_t collect_batch(uint8_t batch, const TaskPlan *plan, MatchStats *stats)\n{'):]
        self.assertIn('move_all1(grasp_value(GP_APPROACH_PUSH)/10.0f',collect)
        harness='#include "grasp_params.h"\n'+harness
        with tempfile.TemporaryDirectory() as tmp:
            c=Path(tmp)/'test.c';exe=Path(tmp)/'test.exe';c.write_text(harness,encoding='utf-8')
            subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Wno-misleading-indentation',
                '-I',str(BASE/'firmware/app'),str(c),'-lm','-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)
    def test_real_parser_accepts_all_screen_commands(self):
        header=(BASE/'firmware/drivers/vision_uart/uart6_ckp.h').read_text(encoding='utf-8')
        uart=(BASE/'firmware/drivers/vision_uart/uart6_ckp.c').read_text(encoding='utf-8')
        packet=header[header.index('typedef struct'):header.index('} HMI_RoutePacket;')+len('} HMI_RoutePacket;')]
        globals_=uart[uart.index('#define HMI_CONFIG_HEAD'):uart.index('/********')]
        parser=uart[uart.index('void HMI_ProcessRxByte'):uart.index('/* ROUTE_RX_TEST_END */')]
        frames=[]
        p=self.p
        for pos in (1,2,3):
            for step in (1,10):
                for action in range(1,16):
                    p.values.update(maction=action,mpos=pos,mstep=step)
                    p.event('b53','codesdown-',True)
                    frames.append(bytes(p.tx));p.tx.clear()
        rows=',\n'.join('{'+','.join(str(v) for v in f)+'}' for f in frames)
        suite='static const uint8_t frames[][14]={'+rows+'};\n'+r'''
int main(void) {
 unsigned i,j,k;uint8_t invalid[14];
 for(i=0;i<sizeof(frames)/14;i++) {
  hmi_config_ready=0;hmi_rx_count=0;
  for(j=0;j<14;j++)HMI_ProcessRxByte(frames[i][j]);
  assert(hmi_config_ready && hmi_packet.kind==5);
  assert(hmi_packet.token==frames[i][5] && hmi_packet.start_zone==frames[i][7]);
  assert(hmi_packet.obstacle_mask==frames[i][8]);
 }
 for(i=0;i<6;i++) {
  memcpy(invalid,frames[0],14);
  if(i==0)invalid[5]=16;if(i==1)invalid[7]=4;if(i==2)invalid[8]=100;
  if(i==3)invalid[6]=1;if(i==4)invalid[9]=1;if(i==5)invalid[2]=6;
  invalid[12]=0;for(k=0;k<12;k++)invalid[12]^=invalid[k];
  hmi_config_ready=0;hmi_rx_count=0;for(j=0;j<14;j++)HMI_ProcessRxByte(invalid[j]);
  assert(!hmi_config_ready);
 }
 hmi_config_ready=0;hmi_config_locked=1;
 for(j=0;j<14;j++)HMI_ProcessRxByte(frames[0][j]);assert(!hmi_config_ready);
 return 0;
}'''
        c='#include <stdint.h>\n#include <assert.h>\n#include <string.h>\n'+'\n'.join((packet,globals_,parser,suite))
        with tempfile.TemporaryDirectory() as tmp:
            source=Path(tmp)/'parser.c';exe=Path(tmp)/'parser.exe';source.write_text(c,encoding='utf-8')
            subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c99','-Wall','-Wextra','-Werror',
                '-Wno-misleading-indentation',str(source),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__=='__main__':unittest.main()
