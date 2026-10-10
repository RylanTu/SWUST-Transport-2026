from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'firmware/app/main.c'
s=SOURCE.read_text(encoding='utf-8');a=s.index('static float nav_raw_lateral_extra(');b=s.index(chr(10)+'}'+chr(10),a)+3
code='#include <stdint.h>\n#include <assert.h>\n#include "navigation_config.h"\ntypedef enum {ST_START,ST_QR,ST_RAW,ST_ROUGH,ST_TEMP} Station;\n'+s[a:b]+"""
int main(void) {
 assert(nav_raw_lateral_extra(2,ST_QR,ST_RAW,0)==NAV_FIRST_RAW_LATERAL_EXTRA_MM);
 assert(nav_raw_lateral_extra(2,ST_ROUGH,ST_RAW,1)==0);
 assert(nav_raw_lateral_extra(1,ST_QR,ST_RAW,0)==0);
 assert(nav_raw_lateral_extra(2,ST_RAW,ST_ROUGH,0)==0);
 assert(nav_raw_lateral_extra(2,ST_TEMP,ST_RAW,1)==NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM);
 assert(nav_raw_lateral_extra(1,ST_TEMP,ST_RAW,1)==NAV_TEMP_TO_RAW_LATERAL_EXTRA_MM);
 assert(nav_raw_lateral_extra(2,ST_TEMP,ST_START,1)==0);
 assert(NAV_FIRST_RAW_LONGITUDINAL_EXTRA_MM==35);
 assert(NAV_TEMP_TO_RAW_SHORTEN_MM==20);
}
"""
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
 c=Path(folder)/'trim.c';exe=Path(folder)/'trim.exe';c.write_text(code)
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I',str(ROOT/'firmware/app'),str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
print('raw lateral: configured first start2 left60; temp return right60; other station routes unchanged')
