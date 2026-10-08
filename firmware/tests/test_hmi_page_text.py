"""Production text writer must address the native page owning each field."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
s=(root/'firmware/app/main.c').read_text(encoding='utf-8')
a=s.index('static void hmi_set_text(const char *component, const char *text)\n{')
b=s.index('static void hmi_show_route_config',a)
function=s[a:b]
harness=r"""
#include <assert.h>
#include <string.h>
#include <stdio.h>
static const char *expected;
static unsigned ends;
static void HMISends(char *cmd){assert(!strcmp(cmd,expected));}
static void HMISendb(unsigned value){assert(value==255);ends++;}
"""
suite=r"""
int main(void){
 expected="page0.t2.txt=\"READY\"";hmi_set_text("t2","READY");
 expected="page1.t31.txt=\"123\"";hmi_set_text("t31","123");
 expected="page1.t34.txt=\"321\"";hmi_set_text("t34","321");
 expected="page2.t40.txt=\"6\"";hmi_set_text("t40","6");
 expected="page2.t35.txt=\"123+123+213+321\"";hmi_set_text("t35","123+123+213+321");
 assert(ends==5);puts("HMI native pages: route, all task groups and result fields use qualified names");
}
"""
with tempfile.TemporaryDirectory() as directory:
 c=Path(directory)/'text.c';exe=Path(directory)/'text.exe'
 c.write_text(harness+function+suite,encoding='utf-8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
