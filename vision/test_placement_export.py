import json
import subprocess
import tempfile
import unittest
from pathlib import Path
import placement_calibration as placement


class PlacementExportTests(unittest.TestCase):
    def test_legacy_ground_slots_migrate_once_without_changing_tray(self):
        legacy=placement.defaults()
        legacy.pop('slot_numbering')
        for group in placement.GROUPS:
            legacy[group].reverse()
        legacy['rough_flat'][0]['push_mm']=109.2
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'placement.json'
            path.write_text(json.dumps(legacy),encoding='utf-8')
            migrated=placement.PlacementCalibration(path).snapshot()
            self.assertEqual(migrated['tray'],legacy['tray'])
            self.assertEqual(migrated['rough_flat'][2]['push_mm'],109.2)
            self.assertEqual(migrated['rough_flat'][0]['yaw_actual_deg'],229)
            self.assertEqual(placement.PlacementCalibration(path).snapshot(),migrated)
            self.assertEqual(json.loads(path.with_suffix('.before-slot-swap.json').read_text()),legacy)

    def test_current_defaults_and_clearance_macros_compile(self):
        data=placement.defaults()
        self.assertEqual(data['tray']['pickup_lift_mm'],33)
        self.assertEqual(data['tray']['dropoff_lift_mm'],25)
        self.assertEqual(data['tray']['yaw_actual_deg'],52.9)
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            (root/'placement_config.h').write_text(placement.header(data),encoding='utf-8')
            code='''#include <assert.h>
#include "placement_config.h"
int main(void) {
assert(TRAY_PICKUP_TURN_LIFT_MM == 25);
assert(ROUGH_CENTER_GRIP_SETTLE_MS == 120);
assert(STATION_DETECT_PUSH_MM == 1.0f);
assert(placement_rough_flat[1].lift_mm == 125);
assert(placement_temp_stack[1].lift_mm == 65);
assert(placement_rough_flat[1].yaw_command_deg == 182.0f);
return 0;
}'''
            (root/'test.c').write_text(code,encoding='utf-8')
            binary=root/'test.exe'
            subprocess.run(['gcc','-std=c99',str(root/'test.c'),'-o',str(binary)],check=True)
            subprocess.run([str(binary)],check=True)

    def test_saved_measurements_survive_updated_defaults(self):
        data=placement.defaults()
        data['rough_flat'][0].update(push_mm=100.3,yaw_actual_deg=139.2)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'placement.json'
            path.write_text(json.dumps(data),encoding='utf-8')
            saved=placement.PlacementCalibration(path).snapshot()
            self.assertEqual(saved,data)


if __name__=='__main__':unittest.main()
