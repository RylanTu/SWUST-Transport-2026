"""只执行主机调度模型和离线解析器，无硬件访问。"""
from pathlib import Path
import subprocess, tempfile, sys, struct, binascii
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"tools"))
from decode_driver_readonly import decode_frames
source=r'''
#include <assert.h>
#include "driver_readonly_plan.h"
int main(void){
 DriverReadonlyPlan p={0};uint8_t c[4];unsigned counts[4]={0};
 for(unsigned t=0;t<8000;t++) {
  unsigned n=driver_readonly_next(&p,t,c);
  if(!n)continue;
  assert(t%100==0 && c[0]>=1 && c[0]<=4 && c[n-1]==0x6B);
  assert(c[1]==0x1F || c[1]==0x21 || c[1]==0x23 || c[1]==0x42 || c[1]==0x35 || c[1]==0x3A || c[1]==0x37 || c[1]==0x24);
  if(c[1]==0x42)assert(n==4 && c[2]==0x6C);else assert(n==3);
  if(c[1]==0x35)counts[c[0]-1]++;
 }
 for(unsigned i=0;i<4;i++)assert(counts[i]>0 && counts[i]==counts[0]);
 assert(driver_readonly_next(&p,60000,c)==3 && c[1]==0x1F);
 p.last_ms=0xfffffff0U;p.metadata_ms=0xffff0000U;
 assert(!driver_readonly_next(&p,20,c));
 assert(driver_readonly_next(&p,100,c));
 return 0;
}'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(source)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/drivers/motor'),str(p/'test.c'),'-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
def frame(msg,part=0,ms=100,drop=0):
 payload=struct.pack('<I4B',256+part,4,0,len(msg),0)+msg.ljust(8,b'\0')
 b=b'MR01'+bytes([1,16,0,0])+struct.pack('<III',1,ms,drop)+payload
 return b+struct.pack('<H',binascii.crc_hqx(b,65535))
r=decode_frames(frame(bytes.fromhex('350100146b')))
assert r[0]['Emm_rpm_if_confirmed']==-20 and 'rpm' not in r[0]
assert decode_frames(frame(bytes.fromhex('350100146b')),'x')[0]['rpm']==-2
pid=bytes([0x21])+b''.join(i.to_bytes(4,'big') for i in [62000,100,200])+b'\x6b'
a=frame(pid[:8]);b=frame(bytes([0x21])+pid[8:],1,110)
assert decode_frames(a+b)[-1]['pid_raw_u32']==[62000,100,200]
assert not decode_frames(b)[0].get('complete')
assert not decode_frames(a+frame(bytes([0x21])+pid[8:],1,500))[-1].get('complete')
assert not decode_frames(a+frame(bytes([0x21])+pid[8:],1,110,1))[-1].get('complete')
assert not decode_frames(frame(bytes.fromhex('35ee6b')))[0].get('complete')
assert not decode_frames(a[:-1]+b'X')
print('PASS: read-only whitelist, rate/fairness/wrap; raw units, PID fragments, timeout/drop/CRC/rejection')
