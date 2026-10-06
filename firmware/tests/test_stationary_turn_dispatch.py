"""Keep stationary turn dispatch and stop handling identical to Oct 3."""
from pathlib import Path
import subprocess
import re
root=Path(__file__).resolve().parents[2]
name='firmware/drivers/board/pid.c'
current=(root/name).read_text(encoding='utf-8')
original=subprocess.check_output(['git','show','f53be59:'+name],cwd=root).decode('utf-8')
def move(source):
    return source[source.index('uint8_t PID_move('):source.index('void PID_move1(')]
candidate=move(current)
candidate=re.sub(r'#if NAV_TRANSLATION_CONTROL_MODE == 1\n    if\(v_x!=0 \|\| v_y!=0\) chassis_stream_begin\(\);\n#endif\n','',candidate)
candidate=re.sub(r'#if NAV_TRANSLATION_CONTROL_MODE == 1\n    chassis_stream_finish\(\);\n    if\(v_x!=0 \|\| v_y!=0\) car_move\(0,0,0\);\n#endif\n','',candidate)
assert candidate==move(original)
assert 'car_chassis_stop_now' not in current
assert 'if(vx==0 && vy==0)' not in current
print('Oct 3 stationary turn: original PID_move and stopping restored')
