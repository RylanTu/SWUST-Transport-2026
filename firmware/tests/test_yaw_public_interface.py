"""纯运动模式也必须从公共头文件得到浮点角度声明，不能依赖动态抓取头。"""
from pathlib import Path
import subprocess, tempfile
root=Path(__file__).resolve().parents[2]
source='''#include <stdint.h>
#include "PWM.h"
_Static_assert(_Generic(arm_yaw_estimated_deg(),float:1,default:0),"yaw return type must be float");
int main(void){return 0;}
'''
with tempfile.TemporaryDirectory(dir=root/'tmp') as folder:
    p=Path(folder)/'probe.c';p.write_text(source,encoding='utf8')
    subprocess.run(['D:/mingw64/bin/gcc.exe','-std=c11','-Werror=implicit-function-declaration','-fsyntax-only','-I'+str(root/'firmware/drivers/board'),str(p)],check=True)
print('PASS: public yaw float declaration, independent of dynamic grasp mode')
