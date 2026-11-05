"""Finish timeout must include slow CAN queries, including millisecond wrap."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
fixture=(root/'firmware/tests/chassis_position_stream_test.c').read_text(encoding='utf-8')
fixture=fixture[:fixture.index('int main(void)')].replace('"../app/','"').replace('"../drivers/board/','"')
fixture=fixture.replace('static unsigned staggered;','static unsigned staggered,query_cost;')
fixture=fixture.replace('{ assert(addr>=1 && addr<=4 && param==S_CPOS);','{ delay_ms(query_cost);assert(addr>=1 && addr<=4 && param==S_CPOS);')
suite=r'''
int main(void){
 for(unsigned wrap=0;wrap<2;wrap++){
  respond=1;query_cost=0;assert(chassis_stream_begin());
  for(unsigned i=0;i<4;i++)stream_last[i]=(int32_t)round(stream_origin[i]);
  if(wrap)waited_ms=0xfffffff0U;
  respond=0;query_cost=12;unsigned start=waited_ms;
  assert(!chassis_stream_finish());
  unsigned elapsed=waited_ms-start;
  unsigned limit=NAV_POSITION_FINISH_TIMEOUT_MS*(1+NAV_POSITION_FINISH_RETRIES);
  assert(elapsed>=limit && elapsed<limit+NAV_POSITION_SETTLE_GRACE_MS+53);
 }
 respond=1;query_cost=0;assert(chassis_stream_begin());
 for(unsigned i=0;i<4;i++)stream_last[i]=(int32_t)round(stream_origin[i]);
 query_cost=12;unsigned start=waited_ms;assert(chassis_stream_finish());
 assert(waited_ms-start>=NAV_POSITION_SETTLE_MS);
 assert(waited_ms-start<NAV_POSITION_SETTLE_MS+156);
 puts("finish: real elapsed timeout with 48 ms query cost, settle duration and timer wrap passed");
}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as d:
 c=Path(d)/'finish.c';e=Path(d)/'finish.exe';c.write_text(fixture+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-Wno-sign-compare','-Wno-unused-function','-I',str(root/'firmware/app'),'-I',str(root/'firmware/drivers/board'),str(c),str(root/'firmware/app/robot_parameters.c'),'-lm','-o',str(e)],check=True)
 subprocess.run([str(e)],check=True)
