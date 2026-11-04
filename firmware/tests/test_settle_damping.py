"""收尾限速防回摆保护：执行真实生产头文件，无硬件访问。"""
from pathlib import Path
import subprocess,tempfile
ROOT=Path(__file__).resolve().parents[2]
s=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "chassis_position_settle.h"
static void fill(double e[4],double value){for(int i=0;i<4;i++)e[i]=value;}
int main(void){
 ChassisPositionSettle s={0};double e[4],v[4]={0};uint16_t rpm[4];
 /* 旧逻辑会按ceil在1/2RPM切换；新逻辑捕获后保持固定限速。 */
 for(int k=0;k<20;k++){fill(e,k%2?8.2:7.8);chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);for(int i=0;i<4;i++)assert(rpm[i]==1);}
 assert(s.captured);
 /* 明显逸出须解除捕获；不能再要求21.8脉冲残差永久保持1RPM。 */
 fill(e,21.8);chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);
 assert(!s.captured);
 for(int k=0;k<8;k++)chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);
 assert(rpm[0]>1);
 /* 新目标重置捕获后，正常大误差依然可收敛，不能永久锁住旧限速。 */
 memset(&s,0,sizeof(s));fill(e,160);
 for(int k=0;k<8;k++)chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);
 assert(rpm[0]>1 && !s.captured);
 /* 有效前进/后退速度已超过候选限速时禁止加速；无效速度不是静止。 */
 for(int sign=-1;sign<=1;sign+=2){
  memset(&s,0,sizeof(s));fill(e,80*sign);fill(v,1000*sign);
  for(int k=0;k<5;k++){chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);assert(rpm[0]<=19 && !s.captured);}
  fill(v,0);for(int k=0;k<8;k++)chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);assert(rpm[0]>1);
 }
 memset(&s,0,sizeof(s));fill(e,80);fill(v,NAN);
 for(int k=0;k<5;k++){chassis_settle_feedback_speeds(&s,e,v,0,25,rpm);assert(rpm[0]==1 && !s.captured);}
 /* 仅一个轮速度无效，不能声称四轮已捕获；该轮不升档。 */
 memset(&s,0,sizeof(s));fill(v,0);
 for(int k=0;k<5;k++)chassis_settle_feedback_speeds(&s,e,v,14,25,rpm);
 assert(rpm[0]==1 && rpm[1]>1 && !s.captured);
 /* 未捕获时也有半档迟滞，避免跨8脉冲边界抖档。 */
 memset(&s,0,sizeof(s));fill(e,8.2);
 chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);assert(rpm[0]==1 && !s.captured);
 fill(e,12.2);chassis_settle_feedback_speeds(&s,e,v,15,25,rpm);assert(rpm[0]==2);
 puts("PASS: capture latch, 8-pulse boundary, signed velocity gating, invalid speed, new target, half-RPM hysteresis");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as d:
 p=Path(d);(p/'test.c').write_text(s,encoding='utf8')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'firmware/app'),'-I'+str(ROOT/'firmware/drivers/board'),str(p/'test.c'),str(ROOT/'firmware/app/robot_parameters.c'),'-lm','-o',str(p/'test.exe')],check=True)
 subprocess.run([str(p/'test.exe')],check=True)
