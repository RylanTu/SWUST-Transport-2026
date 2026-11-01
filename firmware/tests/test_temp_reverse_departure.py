"""Current body-heading transform and forward/reverse route geometry regression."""
from pathlib import Path
import subprocess,tempfile
from source_for_tests import c_function
ROOT=Path(__file__).resolve().parents[2]
s=(ROOT/'firmware/app/main.c').read_text(encoding='utf8')
code=r'''#include <assert.h>
#include <math.h>
#include "robot_config.h"
#include "nav_body_geometry.h"
static float nav_heading_target;
'''+c_function(s,'nav_road_axes')+r'''
int main(void){
 float f,l,rf,rl;
 for(int h=-180;h<=180;h+=90){
  nav_heading_target=h;nav_road_axes(20,-30,&f,&l);
  assert(fabsf(hypotf(f,l)-hypotf(20,30))<.001f);
  nav_heading_target=h+180;nav_road_axes(20,-30,&rf,&rl);
  assert(fabsf(f+rf)<.001f && fabsf(l+rl)<.001f);
  nav_heading_target=h;nav_road_axes(-20,30,&rf,&rl);
  assert(fabsf(f+rf)<.001f && fabsf(l+rl)<.001f);
 }
 return 0;
}
'''
with tempfile.TemporaryDirectory() as directory:
 c=Path(directory)/'test.c';exe=Path(directory)/'test.exe';c.write_text(code)
 for source in (c,ROOT/'firmware/tests/formal_turn_compensation_test.c',ROOT/'firmware/tests/route_endpoint_validation_test.c'):
  subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Wno-unused-function','-Werror','-I',str(ROOT/'firmware/app'),'-I',str(ROOT/'firmware/drivers/board'),str(source),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
