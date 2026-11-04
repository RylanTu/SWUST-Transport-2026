"""Native-page structure, persistence and route protocol checks."""
import copy
import os
import sys
import struct
import unittest
from pathlib import Path
sys.path.insert(0,str(Path('tmp/tjc-usart-hmi-toolchain').resolve()))
sys.path.insert(0,str(Path('hmi').resolve()))
from usarthmi.hmi_inspect import inspect_hmi
from usarthmi.page_format import parse_page_data
from usarthmi.hmi_pagesafe import inspect_page_safe_status
from usarthmi.hmi_cfs import parse_native_cfs_table,compute_native_cfs_crc
from build_panel import panel_simulator

class ThreePageTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  p=Path(os.environ.get('HMI_THREE_PAGE_PATH','hmi/SmartTransport_4_8_THREE_PAGE_NO_FLICKER.HMI'));cls.raw=p.read_bytes();cls.info=inspect_hmi(p)
  cls.pages=[]
  for name in ('0.pa','1.pa','2.pa'):
   e=next(e for e in cls.info.entries if e.name==name)
   data=cls.raw[e.data_offset:e.data_offset+e.length]
   assert inspect_page_safe_status(data).safe_ok
   cls.pages.append(parse_page_data(data))
 def test_project_manifest_registers_all_page_targets(self):
  e=next(e for e in self.info.entries if e.name=='main.HMI')
  manifest=self.raw[e.data_offset:e.data_offset+e.length]
  offset,count=struct.unpack_from('<II',manifest,0x18)
  self.assertEqual(len(manifest),offset+count*16)
  declared=[manifest[i+8:i+16].rstrip(b'\0').decode('ascii')
            for i in range(offset,len(manifest),16)
            if manifest[i:i+8].rstrip(b'\0')==b'pa']
  self.assertEqual(declared,['0.pa','1.pa','2.pa'])
  # Every button target must exist in the project, not just the file directory.
  for page in self.pages:
   for block in page.blocks:
    for token in block.event_tokens:
     if token.startswith('page '):
      self.assertIn(token.split()[1]+'.pa',declared)
 def test_resources_do_not_overlap_and_both_directories_match(self):
  active=[e for e in self.info.entries if e.name and e.field3 & 255 == 0]
  ranges=sorted((e.data_offset,e.data_offset+e.length,e.name) for e in active)
  for begin,end,name in ranges:
   self.assertLessEqual(end,len(self.raw),name)
  for left,right in zip(ranges,ranges[1:]):
   self.assertLessEqual(left[1],right[0],left[2]+' overlaps '+right[2])
  for offset in (0,0x80000):
   self.assertEqual(parse_native_cfs_table(self.raw,offset).trailing_crc,
                    compute_native_cfs_crc(self.raw,offset=offset))
  compact=Path('C:/Users/Rylan/Downloads/SmartTransport_4_8_THREE_PAGE_TEMPLATE.HMI')
  if compact.exists():
   # A vendor-saved header and its resource allocation are retained verbatim.
   donor=compact.read_bytes();info=inspect_hmi(compact)
   e=next(e for e in info.entries if e.name=='main.HMI')
   saved=next(e for e in self.info.entries if e.name=='main.HMI')
   self.assertEqual(self.raw[saved.data_offset:saved.data_offset+saved.length],
                    donor[e.data_offset:e.data_offset+e.length])
   self.assertEqual(len(self.raw),len(donor))
 def test_pages_are_disjoint_and_lightweight(self):
  self.assertEqual([len(p.blocks) for p in self.pages],[50,10,9])
  names=[set(b.objname for b in p.blocks) for p in self.pages]
  self.assertFalse(names[0]&names[1]);self.assertFalse(names[1]&names[2])
  for p in self.pages:
   self.assertEqual([int.from_bytes(b.get_field('id').value,'little') for b in p.blocks],list(range(len(p.blocks))))
   self.assertFalse(any('else'==t.strip() for b in p.blocks for t in b.event_tokens))
 def test_directory_crc_and_persistent_fields(self):
  self.assertEqual(parse_native_cfs_table(self.raw).trailing_crc,compute_native_cfs_crc(self.raw))
  persistent=set('b40 t0 t1 t2 t3 t31 t32 t33 t34 t35 t40 t41 t42'.split())
  for p in self.pages:
   for b in p.blocks:
    if b.objname in persistent:self.assertEqual(int.from_bytes(b.get_field('vscope').value,'little'),1)
  route=self.pages[0].blocks[0]
  self.assertFalse(any(t.startswith(('sys0=','sys1=','cfgok=','cfgseq=')) for t in route.event_tokens))
 def test_switch_buttons_use_one_native_page_command(self):
  targets={'b30':'page 1','b37':'page 2','b31':'page 0','b32':'page 2','b33':'page 0','b34':'page 1'}
  for p in self.pages:
   for b in p.blocks:
    if b.objname in targets:
     i=next(i for i,t in enumerate(b.event_tokens) if t.startswith('codesup-'))
     self.assertEqual(b.event_tokens[i:i+2],['codesup-1',targets[b.objname]])
 def test_route_selection_survives_return(self):
  Panel=panel_simulator(self.pages[0]);panel=Panel()
  panel.values['sys0']=1
  panel.event('b2');panel.event('b3')
  self.assertEqual((panel.values['sys0'],panel.values['sys1']),(2,1))
  panel.reply(1,path=7)
  sequence=panel.values['cfgseq'];tx=bytes(panel.tx)
  panel.event('page0','codesload-',True);panel.event('page0','codesloadend-',True)
  self.assertEqual((panel.values['sys0'],panel.values['sys1'],panel.values['cfgseq'],panel.values['cfgok']),(2,1,sequence,1))
  self.assertEqual(bytes(panel.tx),tx)
  panel.values['runlock']=1
  panel.event('page0','codesloadend-',True)
  self.assertFalse(panel.enabled['b1']);self.assertFalse(panel.enabled['b40'])
  self.assertTrue(panel.enabled['b30']);self.assertTrue(panel.enabled['b37'])
 def test_repeat_paint_does_not_recolour_buttons(self):
  panel=panel_simulator(self.pages[0])()
  panel.event('b2');panel.event('b3');panel.reply(1,path=7)
  colours={k:v for k,v in panel.values.items() if k.endswith('.bco')}
  panel.writes.clear();panel.event('b28','codesdown-',True)
  self.assertFalse(any(k.endswith('.bco') for k in panel.writes))
  self.assertEqual(colours,{k:v for k,v in panel.values.items() if k.endswith('.bco')})
 def test_changed_selection_paints_only_final_colours(self):
  panel=panel_simulator(self.pages[0])()
  panel.writes.clear();panel.event('b2')
  colours=[k for k in panel.writes if k.endswith('.bco')]
  self.assertEqual(len(colours),len(set(colours)))
  self.assertEqual(panel.values['b2.bco'],1183)
if __name__=='__main__':unittest.main()
