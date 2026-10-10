from pathlib import Path
import subprocess, tempfile

ROOT = Path(__file__).resolve().parents[2]
s = (ROOT / "firmware/app/main.c").read_text(encoding="utf-8")
s = s[s.index("/* Keep the compact pose") :s.index("/* START_PROJECTION_TEST_END */")]
s=s.replace('#include "start_heading_prepare.h"','')
config = (ROOT / "firmware/app/start_projection_config.h").read_text()
app = (ROOT / "firmware/app/main.c").read_text(encoding="utf-8")
nav = (ROOT / "firmware/app/main.c").read_text(encoding="utf-8")
run = app[app.index("int main(void)"):]
assert run.index("start_projection_prepare();") < run.index("wait_vision_and_start_zone2(")
launch = nav[nav.index("static uint8_t navigate_start_to_qr(const RouteConfig *config)\n{"):]
assert launch.index("nav_turn(0);") < launch.index("PID_set_overlap_work(start_projection_restore);") < launch.index("nav_start_diagonal(") < launch.index("Serial_SendByte('q')")
assert "start_projection_restore();" not in launch.split("Serial_SendByte('q')")[0]
pid = (ROOT / "firmware/drivers/board/pid.c").read_text(encoding="utf-8")
move = pid[pid.index("uint8_t PID_move("):pid.index("void PID_move1(")]
assert move.index("TIM_Cmd(TIM4, ENABLE);") < move.index("work();")
harness = r"""
#include <stdint.h>
#include <assert.h>
#include <math.h>
#define NAV_DISTANCE_TEST_MODE 0
#define ARM_PUSH_SPEED_RPM 1000
#define ARM_LIFT_SPEED_RPM 2000
static int match_stats, calls, tray_calls, boot_delay;
static void set_wukuaipingtai_Angle(float angle, float time) {
    assert(calls==2 && angle==60 && time==300); ++tray_calls;
}
static int wukuaipingtai_motion_done(void) { return 1; }
static void delay_ms1(int ms) {
    if(ms==500) { assert(calls==0); boot_delay+=ms; }
}
static float push[3], lift[3], yaw[3];
static void hmi_show_stats(void *s, const char *t) {}
static int move_all(float p,int ps,int pa,float l,int ls,int la,float y,int ys) {
    assert(calls<3); if(calls==0) assert(boot_delay==500); push[calls]=p; lift[calls]=l; yaw[calls++]=y; return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    for enabled in (0, 1):
        source = Path(d) / "check.c"
        executable = Path(d) / "check.exe"
        body = r"""
int main(void) {
    start_projection_restore(); assert(calls==0);
    start_projection_prepare();
#if START_PROJECTION_POSE_ENABLED
    assert(boot_delay==500);
    assert(calls==1 && push[0]==160 && lift[0]==0 && tray_calls==0);
    assert(TRAY_BOOT_ANGLE_DEG==0);
    assert(fabsf(ARM_BOOT_PWM_YAW_DEG-30)<0.001f);
    assert(fabsf(yaw[0]-30.0f)<0.001f);
    start_projection_restore(); assert(calls==3 && tray_calls==1);
    assert(push[1]==0 && push[2]==0 && lift[1]==0 && lift[2]==0);
    assert(yaw[1]==yaw[0] && fabsf(yaw[2]-54.9f)<0.001f);
    start_projection_restore(); assert(calls==3 && tray_calls==1);
#else
    start_projection_restore(); assert(calls==0 && boot_delay==0);
    assert(fabsf(ARM_BOOT_PWM_YAW_DEG-54.9f)<0.001f);
    assert(TRAY_BOOT_ANGLE_DEG==60 && tray_calls==0);
#endif
    return 0;
}
"""
        source.write_text(harness + config.replace("START_PROJECTION_POSE_ENABLED 1", f"START_PROJECTION_POSE_ENABLED {enabled}") + s + body)
        subprocess.run(["gcc", str(source), "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True)
print("Start projection: enabled/disabled, PWM angle, parallel launch restore and command ordering passed")
