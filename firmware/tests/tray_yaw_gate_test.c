#include <assert.h>
#include <stdio.h>
#include "../drivers/board/tray_yaw_gate.h"
int main(void)
{
    TrayYawGate gate={0};
    tray_yaw_gate_arm(&gate,2,120);
    assert(!tray_yaw_gate_take(&gate,54,133));
    assert(!tray_yaw_gate_take(&gate,119.9f,133));
    assert(tray_yaw_gate_take(&gate,120,133)==2);
    assert(!tray_yaw_gate_take(&gate,125,133)); /* Exactly one command. */
    tray_yaw_gate_arm(&gate,3,120);
    assert(!tray_yaw_gate_take(&gate,180,54)); /* Returning arm cannot trigger. */
    assert(tray_yaw_gate_take(&gate,121,228)==3);
    tray_yaw_gate_arm(&gate,1,120);
    gate.slot=0; /* Direct indexing cancels a pending outward operation. */
    assert(!tray_yaw_gate_take(&gate,150,180));
    puts("tray yaw gate: waits until outward physical angle 120, triggers once");
    return 0;
}
